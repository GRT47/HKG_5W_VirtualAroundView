package dev.hkgvav.probe;

import android.content.ComponentName;
import android.content.Context;
import android.content.Intent;
import android.graphics.ImageFormat;
import android.graphics.SurfaceTexture;
import android.hardware.Camera;
import android.hardware.RearCamera;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.view.SurfaceHolder;
import java.io.File;
import java.io.FileOutputStream;
import java.lang.reflect.Constructor;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.ThreadFactory;

import hmgapi.hook.Hooks;
import hmgapi.hook.LoadedApp;
import hmgapi.hook.MethodHook;
import hmgapi.hook.ModContext;

/**
 * Hooks android.hardware.RearCamera inside com.hkmc.system.app.rearcamera.
 * Supports:
 *  - rearcam_id1_gl / rearcam_id2_gl: redirects RearCamera.open() -> open(1/2) + GLES2 SurfaceTexture FBO readback.
 *  - camera_api_replace / camera_id1_replace: frees RearCamera(0), opens android.hardware.Camera(0/1) + overlay.
 *  - telemetry_only: stock Direct Display untouched + HSCAN & diagnostics.
 *  With automatic fallback to stock RearCamera Direct Display on 0-frame or error.
 */
public final class RearCameraHooks {
    public static final String DEFAULT_CAPTURE_MODE = "vav_live_gl";
    private static final String CAMERA_ACTIVE_FLAG = ProbeSession.ROOT_DIR + "/.camera_active";
    private static final File AUTO_CAL_FILE = new File(ProbeSession.ROOT_DIR, "auto_cal.txt");
    private static final File AUTO_CAN_PROFILE_FILE = new File(CanProfileStore.PROFILE_FILE_PATH);
    private static final File CAN_LEARN_STATUS_FILE = new File(CanProfileStore.LEARN_STATUS_PATH);
    private static final long CAN_LEARN_POLL_MS = 500L;
    private static final long CAN_LEARN_BANNER_MS = 65000L;
    private static final OnlineSteerCalibrator AUTO_CAL = new OnlineSteerCalibrator();
    private static final CanSignals BG_CAL_SIGNALS = new CanSignals(VehicleProfile.NIRO_EV, true);
    private static volatile VehicleProfile activeProfile = VehicleProfile.NIRO_EV;
    private static volatile boolean cn7;
    private static volatile VehicleProfile learnedCanProfile;
    private static volatile String lastCalOverrideSig = "";
    private static volatile long lastAutoCalSaveMs = 0L;
    private static volatile boolean lastCanLearnSetting;
    private static volatile boolean lastCanResetSetting;
    private static volatile CanLearner activeLearner;
    private static volatile String lastLearnStatusWritten = "";
    private static volatile String lastLearnBannerText = "";
    private static volatile boolean reverseUiOpen;
    private static final long PREOPEN_HSCAN_GUARD_MS = 1800L;
    private static final long COLD_BOOT_PREWARM_DELAY_MS = 500L;
    private static final long POST_HANDOVER_PREWARM_DELAY_MS = 150L;
    private static final long HANDOVER_POLL_INTERVAL_MS = 500L;
    private static final int MAX_HANDOVER_POLL_ATTEMPTS = 140;
    private static final long EARLY_CAM_SVC_RETRY_MS = 3000L;
    private static final int MAX_EARLY_CAM_SVC_ATTEMPTS = 2;
    private static final String CAMERA_SERVICE_CLASS = "com.hkmc.system.app.rearcamera.services.CameraService";
    private static final Handler MAIN_HANDLER = new Handler(Looper.getMainLooper());
    private static final ExecutorService FLAG_EXECUTOR = Executors.newSingleThreadExecutor(new ThreadFactory() {
        @Override
        public Thread newThread(Runnable r) {
            Thread t = new Thread(r, "vav-flag");
            t.setDaemon(true);
            return t;
        }
    });
    private static final ExecutorService PREOPEN_EXECUTOR = Executors.newSingleThreadExecutor(new ThreadFactory() {
        @Override
        public Thread newThread(Runnable r) {
            Thread t = new Thread(r, "vav-preopen");
            t.setDaemon(true);
            return t;
        }
    });
    private static final ThreadLocal<Boolean> IN_INTERNAL = new ThreadLocal<Boolean>() {
        @Override
        protected Boolean initialValue() {
            return Boolean.FALSE;
        }
    };

    private static volatile ModContext modCtx;
    private static volatile LoadedApp loadedApp;
    private static volatile boolean installed;

    private static volatile RearCamera activeCamera;
    // The CN7 OEM handle is released at handover. The later OEM release must not release it twice.
    private static volatile RearCamera releasedCn7Camera;
    private static volatile RearCamera cachedShellRearCam;
    private static volatile RearCamera fallbackRearCam;
    private static volatile RearCamera id1OpenedCamera;
    private static volatile int id1OpenedId = -1;
    private static volatile RearCamera glRearCam;
    private static volatile RearCamera.Parameters cachedStockParams;
    private static volatile boolean replacedByStdCam;
    private static volatile boolean glOwnedCamera;
    private static volatile boolean startPreviewHooked;
    private static volatile boolean earlyStartedAtOpen;
    private static volatile boolean openBypassedStock;
    private static volatile boolean preOpenedByGearR;
    private static volatile boolean stockAdopted;
    private static volatile boolean coldPrewarmAttempted;
    private static volatile boolean cmControlDisabled;
    private static volatile boolean handoverConfirmed;
    private static volatile boolean stockOpenSeen;
    private static volatile int handoverPollAttempts;
    private static volatile boolean postHandoverPrewarmScheduled;
    private static volatile boolean cam0Prewarmed;
    private static volatile boolean readyNoticeShown;
    private static volatile boolean cameraServiceCreated;
    private static volatile int earlyCamSvcAttempts;
    private static volatile long lastEarlyCamSvcMs;
    private static volatile boolean bootCompletedLogged;

    private static volatile int lastStockW = 1140;
    private static volatile int lastStockH = 720;
    private static volatile int lastOverlayX = 140;
    private static volatile int lastOverlayY = 0;

    private static volatile ProbeSession activeSession;
    private static volatile HscanTelemetry sharedHscan;
    private static volatile int bgInvalidWhlStreak;
    private static volatile long lastGearRMs = -1L;
    private static volatile long pendingOpenInMs = -1L;
    private static volatile long pendingOpenOutMs = -1L;
    private static volatile long pendingStartInMs = -1L;
    private static volatile StdCameraBridge stdBridge;
    private static volatile RearCamId1GlBridge glBridge;
    private static volatile VavLiveGlBridge vavLiveBridge;

    private RearCameraHooks() {
    }

    public static synchronized void install(ModContext mod, LoadedApp app) {
        modCtx = mod;
        loadedApp = app;
        if (installed) return;
        installed = true;

        BootLogger.installCrashFlushHandler();
        syncFileLogging(mod);
        setCameraActiveFlag(false);
        final VehicleProfile detectedProfile = SystemInspector.detectVehicleProfile();
        cn7 = detectedProfile == VehicleProfile.CN7;
        final String canMode = normalizeCanProfileMode(mod.settingString("can_profile_mode", "auto"));
        final CanProfileStore.StoredCanProfile stored = CanProfileStore.load(AUTO_CAN_PROFILE_FILE);
        VehicleProfile initialProfile = detectedProfile;
        if (stored != null) {
            VehicleProfile resolved = stored.resolve(detectedProfile);
            if (resolved.isLearned) {
                learnedCanProfile = resolved;
                BG_CAL_SIGNALS.setLearnedCandidate(resolved);
            }
            if ("auto".equals(canMode) || ("learned".equals(canMode) && resolved.isLearned)) {
                initialProfile = resolved;
            }
        }
        if ("de22ev".equals(canMode)) {
            initialProfile = VehicleProfile.NIRO_EV;
        } else if ("ikpe2".equals(canMode)) {
            initialProfile = VehicleProfile.IKPE2;
        }
        final boolean autoEnabled = "auto".equals(canMode);
        if (cn7 && autoEnabled) {
            initialProfile = VehicleProfile.CN7;
            if (stored == null || (!"cn7".equals(stored.profileId) && learnedCanProfile == null)) {
                saveCanProfileAsync(initialProfile, "auto");
            }
        }
        activeProfile = initialProfile;
        BG_CAL_SIGNALS.setAutoDetect(autoEnabled && !cn7);
        BG_CAL_SIGNALS.setProfile(initialProfile);
        AUTO_CAL.setVehicleProfile(initialProfile);
        lastCanLearnSetting = mod.settingBoolean("can_learn_mode", false);
        lastCanResetSetting = mod.settingBoolean("can_profile_reset", false);
        logBoot("RearCameraHooks.install v0.5.24 in " + app.packageName + " (" + app.processName
                + ") profile=" + initialProfile.id
                + " canMode=" + canMode
                + (stored != null ? (" stored=" + stored.source + ":" + stored.profileId) : "")
                + " up=" + SystemClock.uptimeMillis()
                + " boot=" + SystemInspector.getProp("sys.boot_completed")
                + " handover=" + SystemInspector.queryHandoverCompleted(app.context));

        if (sharedHscan == null) {
            FLAG_EXECUTOR.execute(new Runnable() {
                @Override
                public void run() {
                    if (AUTO_CAL.loadFromFile(AUTO_CAL_FILE)) {
                        logBoot("loaded " + AUTO_CAL.summary());
                    }
                }
            });
            BG_CAL_SIGNALS.setSink(new CanSignals.TelemetrySink() {
                @Override
                public void onRelevantRecord(int fn, CanSignals.Snapshot snap, long tMs) {
                    VehicleProfile sigProf = BG_CAL_SIGNALS.profile();
                    if (sigProf != activeProfile) {
                        activeProfile = sigProf;
                        AUTO_CAL.setVehicleProfile(sigProf);
                        HscanTelemetry curHs = sharedHscan;
                        if (curHs != null) {
                            curHs.setVehicleProfile(sigProf);
                        }
                        bgInvalidWhlStreak = 0;
                        saveCanProfileAsync(sigProf, sigProf.isLearned ? "learned" : "auto");
                        logBoot("auto-detected HSCAN vehicle profile=" + sigProf.id);
                    }
                    if (fn == CanSignals.FN_WHL_SPD11) {
                        bgInvalidWhlStreak = OdometryTracker.isWheelSamplePlausible(snap)
                                ? 0 : (bgInvalidWhlStreak + 1);
                    }
                    AUTO_CAL.onTelemetry(fn, snap);
                    if (AUTO_CAL.isDirty() && activeSession == null && (tMs - lastAutoCalSaveMs) >= 60_000L) {
                        lastAutoCalSaveMs = tMs;
                        FLAG_EXECUTOR.execute(new Runnable() {
                            @Override
                            public void run() {
                                AUTO_CAL.saveToFile(AUTO_CAL_FILE);
                            }
                        });
                    }
                }
            });
            HscanTelemetry hs = new HscanTelemetry();
            hs.setVehicleProfile(initialProfile);
            hs.setBackgroundListener(BG_CAL_SIGNALS);
            hs.setGearTransitionListener(new HscanTelemetry.GearTransitionListener() {
                @Override
                public void onGearChanged(int prevGear, int newGear, long uptimeMs) {
                    if (newGear == 7) {
                        lastGearRMs = uptimeMs;
                        scheduleGearRPreOpen(uptimeMs);
                    } else if (prevGear == 7) {
                        scheduleGearRPreOpenCancel();
                    }
                }
            });
            hs.start();
            sharedHscan = hs;
        }
        SplitScreenGuard.installHooks(app.classLoader);
        VavGlEngine.get().prewarmAsync(app.context);
        Class<?> rcCls;
        try {
            rcCls = Hooks.findClass("android.hardware.RearCamera", app.classLoader);
        } catch (Throwable t) {
            logBoot("FATAL: RearCamera class not found: " + t);
            return;
        }

        hookOpen(rcCls);
        hookParameters(rcCls);
        hookPreviewSurface(rcCls);
        hookStatusMethods(rcCls);
        hookStartPreview(rcCls);
        hookStopAndRelease(rcCls);
        hookHandover(rcCls);
        hookCameraService(app.classLoader);
        scheduleColdBootPrewarm();
    }

    public static synchronized void onConfigOrEnableChanged(ModContext mod) {
        if (!installed || mod == null) {
            return;
        }
        modCtx = mod;
        syncFileLogging(mod);
        if (!mod.enabled()) {
            cancelCanLearn("모드가 비활성화되어 학습이 중단되었습니다.");
            stopEverything("mod_disabled", false);
            return;
        }
        boolean reqReset = mod.settingBoolean("can_profile_reset", false);
        if (reqReset && !lastCanResetSetting) {
            resetSavedCanProfile();
        }
        lastCanResetSetting = reqReset;
        applyCanProfileMode(mod);
        boolean reqLearn = mod.settingBoolean("can_learn_mode", false);
        if (reqLearn && !lastCanLearnSetting) {
            startCanLearn();
        } else if (!reqLearn && lastCanLearnSetting) {
            cancelCanLearn("사용자가 학습을 취소했습니다.");
        }
        lastCanLearnSetting = reqLearn;
    }

    private static void resetSavedCanProfile() {
        cancelCanLearn("CAN 프로파일 초기화로 학습이 중단되었습니다.");
        learnedCanProfile = null;
        VehicleProfile base = SystemInspector.detectVehicleProfile();
        activeProfile = base;
        BG_CAL_SIGNALS.setLearnedCandidate(null);
        BG_CAL_SIGNALS.setProfile(base);
        BG_CAL_SIGNALS.setAutoDetect(!cn7);
        AUTO_CAL.setVehicleProfile(base);
        HscanTelemetry hs = sharedHscan;
        if (hs != null) {
            hs.setVehicleProfile(base);
        }
        lastLearnStatusWritten = "";
        FLAG_EXECUTOR.execute(new Runnable() {
            @Override
            public void run() {
                try {
                    if (AUTO_CAN_PROFILE_FILE.exists()) {
                        AUTO_CAN_PROFILE_FILE.delete();
                    }
                    if (CAN_LEARN_STATUS_FILE.exists()) {
                        CAN_LEARN_STATUS_FILE.delete();
                    }
                } catch (Throwable ignored) {
                }
            }
        });
        logBoot("CAN profile reset: deleted auto_can_profile.json, restarted auto-detect from " + base.id);
        if (cn7) saveCanProfileAsync(base, "auto");
    }

    public static void notifyAutoProfileDetected(VehicleProfile vp) {
        if (vp == null) return;
        VehicleProfile prev = activeProfile;
        if (prev != null && prev.id.equals(vp.id)) {
            return;
        }
        activeProfile = vp;
        BG_CAL_SIGNALS.setProfile(vp);
        AUTO_CAL.setVehicleProfile(vp);
        HscanTelemetry hs = sharedHscan;
        if (hs != null) {
            hs.setVehicleProfile(vp);
        }
        saveCanProfileAsync(vp, vp.isLearned ? "learned" : "auto");
        logBoot("session auto-detected HSCAN vehicle profile=" + vp.id);
    }

    private static String normalizeCanProfileMode(String raw) {
        if (raw == null) return "auto";
        String m = raw.trim().toLowerCase(Locale.US);
        if ("de22ev".equals(m) || "ikpe2".equals(m) || "learned".equals(m)) {
            return m;
        }
        return "auto";
    }

    private static void applyCanProfileMode(ModContext mod) {
        if (mod == null) return;
        String mode = normalizeCanProfileMode(mod.settingString("can_profile_mode", "auto"));
        VehicleProfile target = activeProfile != null ? activeProfile : SystemInspector.detectVehicleProfile();
        boolean autoEn = false;
        if ("auto".equals(mode)) {
            autoEn = !cn7;
            if (cn7) target = VehicleProfile.CN7;
        } else if ("de22ev".equals(mode)) {
            target = VehicleProfile.NIRO_EV;
        } else if ("ikpe2".equals(mode)) {
            target = VehicleProfile.IKPE2;
        } else if ("learned".equals(mode)) {
            VehicleProfile lp = learnedCanProfile;
            if (lp == null) {
                CanProfileStore.StoredCanProfile sp = CanProfileStore.load(AUTO_CAN_PROFILE_FILE);
                if (sp != null) {
                    VehicleProfile res = sp.resolve(SystemInspector.detectVehicleProfile());
                    if (res.isLearned) {
                        lp = res;
                        learnedCanProfile = res;
                        BG_CAL_SIGNALS.setLearnedCandidate(res);
                    }
                }
            }
            if (lp != null) {
                target = lp;
            } else {
                logBoot("can_profile_mode=learned requested but no learned profile saved; keeping " + target.id);
            }
        }
        BG_CAL_SIGNALS.setAutoDetect(autoEn);
        if (target != null && (activeProfile == null || !target.id.equals(activeProfile.id))) {
            activeProfile = target;
            BG_CAL_SIGNALS.setProfile(target);
            AUTO_CAL.setVehicleProfile(target);
            HscanTelemetry hs = sharedHscan;
            if (hs != null) {
                hs.setVehicleProfile(target);
            }
            logBoot("can_profile_mode applied=" + mode + " profile=" + target.id + " autoDetect=" + autoEn);
        }
    }

    private static void saveCanProfileAsync(final VehicleProfile vp, final String source) {
        if (vp == null) return;
        final long nowMs = System.currentTimeMillis();
        FLAG_EXECUTOR.execute(new Runnable() {
            @Override
            public void run() {
                CanProfileStore.StoredCanProfile sp =
                        CanProfileStore.StoredCanProfile.fromProfile(vp, source, nowMs);
                if (CanProfileStore.save(AUTO_CAN_PROFILE_FILE, sp)) {
                    logBoot("saved auto_can_profile.json source=" + source + " id=" + vp.id);
                }
            }
        });
    }

    private static boolean isCanLearning() {
        CanLearner l = activeLearner;
        return l != null && l.isActive();
    }

    private static final Runnable CAN_LEARN_POLL = new Runnable() {
        @Override
        public void run() {
            CanLearner l = activeLearner;
            if (l == null) return;
            long nowMs = SystemClock.uptimeMillis();
            boolean revNow = reverseUiOpen || (activeSession != null);
            l.tick(nowMs, revNow);
            String kv = l.statusKeyValue();
            if (!kv.equals(lastLearnStatusWritten)) {
                lastLearnStatusWritten = kv;
                final String payload = kv;
                FLAG_EXECUTOR.execute(new Runnable() {
                    @Override
                    public void run() {
                        CanProfileStore.writeStatus(CAN_LEARN_STATUS_FILE, payload);
                    }
                });
            }
            String banner = l.bannerText();
            Context ctx = loadedApp != null ? loadedApp.context : null;
            if (l.isDone()) {
                HscanTelemetry hs = sharedHscan;
                if (hs != null) hs.setLearnListener(null);
                activeLearner = null;
                VehicleProfile base = SystemInspector.detectVehicleProfile();
                VehicleProfile learned = l.buildLearnedProfile(base);
                CanProfileStore.StoredCanProfile sp = l.toStoredProfile(System.currentTimeMillis());
                if (learned != null && sp != null) {
                    learnedCanProfile = learned;
                    activeProfile = learned;
                    BG_CAL_SIGNALS.setLearnedCandidate(learned);
                    BG_CAL_SIGNALS.setAutoDetect(false);
                    BG_CAL_SIGNALS.setProfile(learned);
                    AUTO_CAL.setVehicleProfile(learned);
                    if (hs != null) hs.setVehicleProfile(learned);
                    final CanProfileStore.StoredCanProfile toSave = sp;
                    FLAG_EXECUTOR.execute(new Runnable() {
                        @Override
                        public void run() {
                            CanProfileStore.save(AUTO_CAN_PROFILE_FILE, toSave);
                        }
                    });
                    logBoot("CAN learn DONE: " + learned.displayName);
                }
                lastLearnBannerText = "";
                if (ctx != null && banner.length() > 0) {
                    ReadyBanner.show(ctx, banner, ReadyBanner.ACCENT_SAVED, 5000L);
                }
                return;
            }
            if (l.isFailed()) {
                HscanTelemetry hs = sharedHscan;
                if (hs != null) hs.setLearnListener(null);
                activeLearner = null;
                lastLearnBannerText = "";
                logBoot("CAN learn FAILED: " + l.failReason());
                if (ctx != null && banner.length() > 0) {
                    ReadyBanner.show(ctx, banner, ReadyBanner.ACCENT_ERROR, 5000L);
                }
                return;
            }
            if (ctx != null && banner.length() > 0 && !banner.equals(lastLearnBannerText)) {
                lastLearnBannerText = banner;
                ReadyBanner.show(ctx, banner, ReadyBanner.ACCENT_SAVING, CAN_LEARN_BANNER_MS);
            }
            MAIN_HANDLER.postDelayed(this, CAN_LEARN_POLL_MS);
        }
    };

    private static void startCanLearn() {
        if (!installed) {
            return;
        }
        HscanTelemetry hs = sharedHscan;
        if (hs == null) {
            logBoot("CAN learn aborted: sharedHscan is null");
            final String err = "state=FAILED\nstep=12\nprogress=0/" + CanLearner.TOTAL_STEPS
                    + "\nmessage=HSCAN 소켓이 아직 준비되지 않았습니다.\ngear=pending\nsas=pending\nwhl=pending\n";
            lastLearnStatusWritten = err;
            FLAG_EXECUTOR.execute(new Runnable() {
                @Override
                public void run() {
                    CanProfileStore.writeStatus(CAN_LEARN_STATUS_FILE, err);
                }
            });
            return;
        }
        CanLearner l = new CanLearner(cn7 ? VehicleProfile.CN7 : null);
        l.start(SystemClock.uptimeMillis());
        activeLearner = l;
        lastLearnStatusWritten = "";
        lastLearnBannerText = "";
        hs.setLearnListener(l);
        logBoot("CAN learn STARTED");
        MAIN_HANDLER.removeCallbacks(CAN_LEARN_POLL);
        MAIN_HANDLER.post(CAN_LEARN_POLL);
    }

    private static void cancelCanLearn(String reason) {
        CanLearner l = activeLearner;
        if (l == null) return;
        l.cancel(reason);
        MAIN_HANDLER.removeCallbacks(CAN_LEARN_POLL);
        MAIN_HANDLER.post(CAN_LEARN_POLL);
    }

    private static void syncFileLogging(ModContext mod) {
        if (mod == null) return;
        String mode = mod.settingString("capture_mode", DEFAULT_CAPTURE_MODE);
        boolean dbg = mod.settingBoolean("debug_logging", false);
        BootLogger.setFileLoggingEnabled(dbg || !DEFAULT_CAPTURE_MODE.equals(mode));
    }

    private static void hookOpen(Class<?> rcCls) {
        tryHook(rcCls, "open", new MethodHook() {
            @Override
            protected void beforeHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                stockOpenSeen = true;
                handoverConfirmed = true;
                reverseUiOpen = true;
                pendingOpenInMs = SystemClock.uptimeMillis();
                try {
                    RearCamera adopted = adoptGearRPreOpenAtOpen(pendingOpenInMs);
                    if (adopted != null) {
                        param.setResult(adopted);
                        logBoot("RearCamera.open() adopted gear-R preopen -> 0ms handoff");
                        return;
                    }
                } catch (Throwable t) {
                    logBoot("adoptGearRPreOpen err: " + t);
                }
                VavLiveGlBridge.awaitCameraClosed(1200L);
                try {
                    ModContext mod = modCtx;
                    if (mod == null || !mod.enabled()) return;
                    String mode = mod.settingString("capture_mode", DEFAULT_CAPTURE_MODE);
                    // Keep OEM open/parameters and wait for its warning UI to attach.
                    if (cn7 && DEFAULT_CAPTURE_MODE.equals(mode)) return;
                    if (DEFAULT_CAPTURE_MODE.equals(mode)
                            && (cachedShellRearCam == null || cachedStockParams == null)
                            && isColdBootPrewarmEnabled()) {
                        ensureReflectionRearCamShell("open_bypass");
                    }
                    if (DEFAULT_CAPTURE_MODE.equals(mode)
                            && cachedShellRearCam != null && cachedStockParams != null) {
                        pendingOpenOutMs = SystemClock.uptimeMillis();
                        if (startLiveAtOpen(cachedShellRearCam, false, "open.before_bypass")) {
                            openBypassedStock = true;
                            param.setResult(cachedShellRearCam);
                            logBoot("RearCamera.open() bypassed -> early VavLiveGl");
                            return;
                        }
                    }
                    int targetId = "rearcam_id1_gl".equals(mode) ? 1
                            : ("rearcam_id2_gl".equals(mode) ? 2 : -1);
                    if (targetId > 0) {
                        IN_INTERNAL.set(Boolean.TRUE);
                        try {
                            RearCamera cam1 = RearCamera.open(targetId);
                            if (cam1 != null) {
                                id1OpenedCamera = cam1;
                                id1OpenedId = targetId;
                                replacedByStdCam = false;
                                glOwnedCamera = false;
                                activeCamera = cam1;
                                logBoot("rearcam_id" + targetId + "_gl: redirected open() -> open(" + targetId + ") " + cam1);
                                param.setResult(cam1);
                                return;
                            }
                        } catch (Throwable t) {
                            logBoot("rearcam_id" + targetId + "_gl open(" + targetId + ") failed, using stock open(): " + t);
                        } finally {
                            IN_INTERNAL.set(Boolean.FALSE);
                        }
                    }
                    id1OpenedCamera = null;
                    id1OpenedId = -1;
                } catch (Throwable t) {
                    logBoot("open.before err: " + t);
                }
            }

            @Override
            protected void afterHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                if (openBypassedStock && param.getResult() == cachedShellRearCam) {
                    return;
                }
                try {
                    Object res = param.getResult();
                    if (res instanceof RearCamera) {
                        pendingOpenOutMs = SystemClock.uptimeMillis();
                        RearCamera rc = (RearCamera) res;
                        if (rc == releasedCn7Camera) releasedCn7Camera = null;
                        cachedShellRearCam = rc;
                        activeCamera = rc;
                        replacedByStdCam = false;
                        glOwnedCamera = false;
                        if (res != id1OpenedCamera) {
                            id1OpenedCamera = null;
                            id1OpenedId = -1;
                        }
                        IN_INTERNAL.set(Boolean.TRUE);
                        try {
                            RearCamera.Parameters p = rc.getParameters();
                            if (p != null) {
                                cachedStockParams = p;
                            }
                        } catch (Throwable ignored) {
                        } finally {
                            IN_INTERNAL.set(Boolean.FALSE);
                        }
                        logBoot("RearCamera.open() -> " + res + " gear=" + safeGear() + " type=" + safeCamType());
                        ModContext mod = modCtx;
                        if (mod != null && mod.enabled()
                                && DEFAULT_CAPTURE_MODE.equals(mod.settingString("capture_mode", DEFAULT_CAPTURE_MODE))
                                && res != id1OpenedCamera && !cn7) {
                            startLiveAtOpen(rc, true, "open.after");
                        }
                    }
                } catch (Throwable t) {
                    logBoot("open.after err: " + t);
                }
            }
        });

        tryHook(rcCls, "open", int.class, new MethodHook() {
            @Override
            protected void beforeHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                pendingOpenInMs = SystemClock.uptimeMillis();
                VavLiveGlBridge.awaitCameraClosed(1200L);
            }

            @Override
            protected void afterHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                try {
                    Object res = param.getResult();
                    if (res instanceof RearCamera) {
                        activeCamera = (RearCamera) res;
                        logBoot("RearCamera.open(" + param.args[0] + ") -> " + res);
                    }
                } catch (Throwable t) {
                    logBoot("open(int).after err: " + t);
                }
            }
        });
    }

    private static void hookParameters(Class<?> rcCls) {
        tryHook(rcCls, "getParameters", new MethodHook() {
            @Override
            protected void beforeHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                if (replacedByStdCam && param.thisObject == activeCamera) {
                    param.setResult(cachedStockParams);
                }
            }

            @Override
            protected void afterHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                if ((replacedByStdCam || glOwnedCamera) && param.thisObject == activeCamera) return;
                Object res = param.getResult();
                if (res instanceof RearCamera.Parameters) {
                    cachedStockParams = (RearCamera.Parameters) res;
                }
            }
        });

        tryHook(rcCls, "setParameters", RearCamera.Parameters.class, new MethodHook() {
            @Override
            protected void beforeHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                if ((replacedByStdCam || glOwnedCamera) && param.thisObject == activeCamera) {
                    try {
                        recordStockParams((RearCamera.Parameters) param.args[0]);
                    } catch (Throwable t) {
                        logBoot("setParameters.before err: " + t);
                    }
                    param.setResult(null);
                }
            }

            @Override
            protected void afterHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                if ((replacedByStdCam || glOwnedCamera) && param.thisObject == activeCamera) return;
                try {
                    recordStockParams((RearCamera.Parameters) param.args[0]);
                } catch (Throwable t) {
                    logBoot("setParameters err: " + t);
                }
            }
        });
    }

    private static void recordStockParams(RearCamera.Parameters p) {
        if (p == null) return;
        cachedStockParams = p;
        int[] sz = null;
        int[] ov = null;
        String flat = null;
        int fmt = -1;
        try { sz = SystemInspector.readSizeFields(p.getPreviewSize()); } catch (Throwable ignored) {}
        try { ov = SystemInspector.readSizeFields(p.getPreviewOverlay()); } catch (Throwable ignored) {}
        if (sz == null || ov == null) {
            try { flat = p.flatten(); } catch (Throwable ignored) {}
            if (sz == null) sz = SystemInspector.parseFlattenSize(flat, "preview-size");
            if (ov == null) ov = SystemInspector.parseFlattenSize(flat, "preview-overlay");
        }
        try { fmt = p.getPreviewFormat(); } catch (Throwable ignored) {}
        if (sz != null && sz[0] > 0 && sz[1] > 0) {
            lastStockW = sz[0];
            lastStockH = sz[1];
        }
        if (ov != null && ov[0] >= 0 && ov[1] >= 0) {
            lastOverlayX = ov[0];
            lastOverlayY = ov[1];
        }
        String msg = String.format(Locale.US, "setParameters %dx%d ov=%dx%d fmt=%d",
                sz != null ? sz[0] : -1, sz != null ? sz[1] : -1,
                ov != null ? ov[0] : -1, ov != null ? ov[1] : -1, fmt);
        logBoot(msg);
        ProbeSession s = activeSession;
        if (s != null) s.addEvent(msg);
    }

    private static void hookPreviewSurface(Class<?> rcCls) {
        tryHook(rcCls, "setPreviewDisplay", SurfaceHolder.class, new MethodHook() {
            @Override
            protected void beforeHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                if ((replacedByStdCam || glOwnedCamera) && param.thisObject == activeCamera) {
                    param.setResult(null);
                }
            }

            @Override
            protected void afterHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                if ((replacedByStdCam || glOwnedCamera) && param.thisObject == activeCamera) return;
                try {
                    SurfaceHolder h = (SurfaceHolder) param.args[0];
                    String msg = "setPreviewDisplay holder=" + (h == null ? "null" : String.valueOf(h.getSurfaceFrame()));
                    logBoot(msg);
                    ProbeSession s = activeSession;
                    if (s != null) s.addEvent(msg);
                    if (!startPreviewHooked && h != null && param.thisObject instanceof RearCamera) {
                        startModeOnPreview((RearCamera) param.thisObject, "setPreviewDisplay_fallback");
                    }
                } catch (Throwable t) {
                    logBoot("setPreviewDisplay err: " + t);
                }
            }
        });

        tryHook(rcCls, "setPreviewTexture", SurfaceTexture.class, new MethodHook() {
            @Override
            protected void beforeHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                if ((replacedByStdCam || glOwnedCamera) && param.thisObject == activeCamera) {
                    param.setResult(null);
                }
            }
        });

        tryHook(rcCls, "setPreviewCallback", RearCamera.PreviewCallback.class, new MethodHook() {
            @Override
            protected void beforeHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                if ((replacedByStdCam || glOwnedCamera) && param.thisObject == activeCamera) {
                    param.setResult(null);
                }
            }
        });

        tryHook(rcCls, "setPreviewCallbackWithBuffer", RearCamera.PreviewCallback.class, new MethodHook() {
            @Override
            protected void beforeHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                if ((replacedByStdCam || glOwnedCamera) && param.thisObject == activeCamera) {
                    param.setResult(null);
                }
            }
        });

        tryHook(rcCls, "addCallbackBuffer", byte[].class, new MethodHook() {
            @Override
            protected void beforeHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                if ((replacedByStdCam || glOwnedCamera) && param.thisObject == activeCamera) {
                    param.setResult(null);
                }
            }
        });
    }

    private static void hookStatusMethods(Class<?> rcCls) {
        tryHook(rcCls, "checkVideoSignal", new MethodHook() {
            @Override
            protected void beforeHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                if ((replacedByStdCam || glOwnedCamera) && param.thisObject == activeCamera) {
                    param.setResult(Integer.valueOf(1));
                }
            }
        });

        tryHook(rcCls, "previewEnabled", new MethodHook() {
            @Override
            protected void beforeHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                if ((replacedByStdCam || glOwnedCamera) && param.thisObject == activeCamera) {
                    param.setResult(Boolean.TRUE);
                }
            }
        });
    }

    private static void hookStartPreview(Class<?> rcCls) {
        boolean ok = tryHook(rcCls, "startPreview", new MethodHook() {
            @Override
            protected void beforeHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                try {
                    if (!(param.thisObject instanceof RearCamera)) return;
                    pendingStartInMs = SystemClock.uptimeMillis();
                    RearCamera cam = (RearCamera) param.thisObject;
                    if (earlyStartedAtOpen && replacedByStdCam && cam == activeCamera) {
                        ProbeSession sess = activeSession;
                        VavLiveGlBridge vb = vavLiveBridge;
                        if (sess != null && sess.isActive() && vb != null) {
                            sess.perf().applyEntryMarks(-1L, -1L, -1L, pendingStartInMs, -1L);
                            sess.addEvent("startPreview.before early_active bypass=" + openBypassedStock + " preopen=" + preOpenedByGearR);
                            Context ctx = loadedApp != null ? loadedApp.context : null;
                            vb.attachOverlayWindow(ctx, sess, sess.config(), lastOverlayX, lastOverlayY,
                                    preOpenedByGearR, makeFallbackHandler(sess));
                            param.setResult(null);
                            return;
                        }
                    }
                    activeCamera = cam;
                    boolean skipStock = startModeOnPreview(cam, "startPreview.before");
                    if (skipStock) {
                        param.setResult(null);
                    }
                } catch (Throwable t) {
                    logBoot("startPreview.before err: " + t);
                }
            }

            @Override
            protected void afterHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                ProbeSession s = activeSession;
                if (s != null && s.isActive()) {
                    s.perf().applyEntryMarks(-1L, -1L, -1L, -1L, SystemClock.uptimeMillis());
                    s.addEvent("startPreview.after replaced=" + replacedByStdCam + " gl=" + glOwnedCamera + " id=" + id1OpenedId);
                }
            }
        });
        startPreviewHooked = ok;
        logBoot("hook startPreview ok=" + ok);
    }

    private static void hookStopAndRelease(Class<?> rcCls) {
        tryHook(rcCls, "stopPreview", new MethodHook() {
            @Override
            protected void beforeHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                boolean retired = cn7 && param.thisObject == releasedCn7Camera;
                if (param.thisObject != activeCamera || (retired && activeSession == null)) {
                    if (retired) param.setResult(null);
                    return;
                }
                boolean handled = retired || replacedByStdCam || glOwnedCamera;
                try {
                    stopEverything("stopPreview", false);
                } catch (Throwable t) {
                    logBoot("stopPreview err: " + t);
                }
                if (handled) {
                    param.setResult(null);
                }
            }
        });

        tryHook(rcCls, "release", new MethodHook() {
            @Override
            protected void beforeHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                boolean retired = cn7 && param.thisObject == releasedCn7Camera;
                if (retired) releasedCn7Camera = null;
                if (param.thisObject != activeCamera) {
                    if (retired) param.setResult(null);
                    return;
                }
                boolean handled = retired || replacedByStdCam || glOwnedCamera;
                try {
                    stopEverything("release", false);
                    activeCamera = null;
                } catch (Throwable t) {
                    logBoot("release err: " + t);
                }
                if (handled) {
                    param.setResult(null);
                }
            }
        });
    }

    private static void hookHandover(Class<?> rcCls) {
        tryHook(rcCls, "stopEarlyCamera", new MethodHook() {
            @Override
            protected void afterHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                logBoot("RearCamera.stopEarlyCamera() -> " + param.getResult());
            }
        });
        tryHook(rcCls, "disableCMControl", new MethodHook() {
            @Override
            protected void afterHookedMethod(Param param) {
                if (Boolean.TRUE.equals(IN_INTERNAL.get())) return;
                cmControlDisabled = true;
                handoverConfirmed = true;
                logBoot("RearCamera.disableCMControl() up=" + SystemClock.uptimeMillis()
                        + " -> " + param.getResult() + " (earlycamera unloaded)");
                if (isColdBootPrewarmEnabled()) {
                    schedulePostHandoverPrewarm();
                } else {
                    notifyVavReadyOnce("handover_complete");
                }
            }
        });
    }

    private static void hookCameraService(ClassLoader cl) {
        if (cl == null) {
            return;
        }
        try {
            Class<?> svcCls = Hooks.findClass(CAMERA_SERVICE_CLASS, cl);
            tryHook(svcCls, "onCreate", new MethodHook() {
                @Override
                protected void beforeHookedMethod(Param param) {
                    cameraServiceCreated = true;
                    logBoot("CameraService.onCreate() up=" + SystemClock.uptimeMillis()
                            + " earlyTriggered=" + (earlyCamSvcAttempts > 0)
                            + " handover=" + isEarlyCameraHandoverCompleted());
                }
            });
        } catch (Throwable t) {
            logBoot("hookCameraService skipped: " + t);
        }
    }

    private static int[] resolveCaptureSize(ProbeSession.Config cfg, boolean liveMode) {
        if (liveMode) {
            int[] resolved = VavCalibration.resolvePreviewSize(cfg.previewSize, SystemInspector.boardPlatform());
            if (resolved != null) {
                return resolved;
            }
            return new int[] { 1280, 720 };
        }
        int w = lastStockW > 0 ? lastStockW : 1140;
        int h = lastStockH > 0 ? lastStockH : 720;
        return new int[] { w, h };
    }

    private static VavLiveGlBridge.FallbackHandler makeFallbackHandler(final ProbeSession sess) {
        return new VavLiveGlBridge.FallbackHandler() {
            @Override
            public void onFallback(String reason) {
                restoreStockDirectDisplay(sess, reason);
            }
        };
    }

    private static boolean isColdBootPrewarmEnabled() {
        if (cn7) return false;
        ModContext mod = modCtx;
        return mod != null && mod.enabled()
                && DEFAULT_CAPTURE_MODE.equals(mod.settingString("capture_mode", DEFAULT_CAPTURE_MODE))
                && mod.settingBoolean("cold_boot_prewarm", true);
    }

    private static boolean isReadyNoticeEnabled() {
        ModContext mod = modCtx;
        return mod != null && mod.enabled()
                && DEFAULT_CAPTURE_MODE.equals(mod.settingString("capture_mode", DEFAULT_CAPTURE_MODE))
                && mod.settingBoolean("show_ready_notice", true);
    }

    private static synchronized void notifyVavReadyOnce(String reason) {
        if (readyNoticeShown || !isReadyNoticeEnabled()) {
            return;
        }
        if (activeSession != null || isCurrentlyInReverse()) {
            return;
        }
        Context ctx = loadedApp != null ? loadedApp.context : null;
        if (ctx == null) {
            return;
        }
        readyNoticeShown = true;
        logBoot("readyBanner shown (" + reason + ") up=" + SystemClock.uptimeMillis());
        ReadyBanner.show(ctx, "어라운드뷰 준비 완료", ReadyBanner.DEFAULT_DURATION_MS);
    }

    private static boolean isEarlyCameraHandoverCompleted() {
        if (handoverConfirmed || cmControlDisabled || stockOpenSeen) {
            return true;
        }
        Context ctx = loadedApp != null ? loadedApp.context : null;
        Boolean res = SystemInspector.queryHandoverCompleted(ctx);
        if (Boolean.TRUE.equals(res)) {
            handoverConfirmed = true;
            return true;
        }
        return false;
    }

    private static boolean isCurrentlyInReverse() {
        HscanTelemetry h = sharedHscan;
        return (h != null && h.currentGear() == 7) || safeGear() == 1;
    }

    private static void scheduleColdBootPrewarm() {
        scheduleColdBootPrewarmAfter(COLD_BOOT_PREWARM_DELAY_MS);
    }

    private static void scheduleColdBootPrewarmAfter(long delayMs) {
        MAIN_HANDLER.postDelayed(new Runnable() {
            @Override
            public void run() {
                PREOPEN_EXECUTOR.execute(new Runnable() {
                    @Override
                    public void run() {
                        runColdBootPrewarm();
                    }
                });
            }
        }, delayMs);
    }

    private static void schedulePostHandoverPrewarm() {
        if (postHandoverPrewarmScheduled || cam0Prewarmed || !isColdBootPrewarmEnabled()) {
            return;
        }
        postHandoverPrewarmScheduled = true;
        MAIN_HANDLER.postDelayed(new Runnable() {
            @Override
            public void run() {
                PREOPEN_EXECUTOR.execute(new Runnable() {
                    @Override
                    public void run() {
                        runPostHandoverPrewarm();
                    }
                });
            }
        }, POST_HANDOVER_PREWARM_DELAY_MS);
    }

    private static void maybeEarlyStartCameraService() {
        if (cameraServiceCreated || !isColdBootPrewarmEnabled()
                || activeSession != null || isCurrentlyInReverse()
                || isEarlyCameraHandoverCompleted()) {
            return;
        }
        if (!"1".equals(SystemInspector.getProp("sys.boot_completed"))) {
            return;
        }
        long now = SystemClock.uptimeMillis();
        boolean pgsReg = SystemInspector.isPgsServiceRegistered();
        if (!bootCompletedLogged) {
            bootCompletedLogged = true;
            logBoot("sys.boot_completed=1 detected up=" + now + " pgs=" + pgsReg + " camSvc=" + cameraServiceCreated);
        }
        if (!pgsReg || earlyCamSvcAttempts >= MAX_EARLY_CAM_SVC_ATTEMPTS) {
            return;
        }
        if (lastEarlyCamSvcMs > 0L && (now - lastEarlyCamSvcMs) < EARLY_CAM_SVC_RETRY_MS) {
            return;
        }
        Context ctx = loadedApp != null ? loadedApp.context : null;
        if (ctx == null) {
            return;
        }
        try {
            earlyCamSvcAttempts++;
            lastEarlyCamSvcMs = now;
            Intent svc = new Intent();
            svc.setClassName(ctx.getPackageName(), CAMERA_SERVICE_CLASS);
            ComponentName cn = ctx.startService(svc);
            logBoot("earlyStartCameraService #" + earlyCamSvcAttempts + " up=" + now + " -> " + cn);
        } catch (Throwable t) {
            logBoot("earlyStartCameraService #" + earlyCamSvcAttempts + " err up=" + now + ": " + t);
        }
    }

    private static void runColdBootPrewarm() {
        if (coldPrewarmAttempted) return;
        boolean wantPrewarm = isColdBootPrewarmEnabled();
        boolean wantNotice = isReadyNoticeEnabled();
        if (!wantPrewarm && !wantNotice) {
            coldPrewarmAttempted = true;
            return;
        }
        if (activeSession != null) return;

        if (!isEarlyCameraHandoverCompleted()) {
            maybeEarlyStartCameraService();
            if (!cmControlDisabled && !cam0Prewarmed && handoverPollAttempts < MAX_HANDOVER_POLL_ATTEMPTS) {
                handoverPollAttempts++;
                if (handoverPollAttempts == 1) {
                    logBoot("coldBoot prewarm deferred (handover incomplete) up=" + SystemClock.uptimeMillis());
                }
                scheduleColdBootPrewarmAfter(HANDOVER_POLL_INTERVAL_MS);
            }
            return;
        }

        coldPrewarmAttempted = true;
        if (wantPrewarm && (cachedShellRearCam == null || cachedStockParams == null)) {
            boolean inRev = isCurrentlyInReverse();
            if (!inRev) {
                warmCamera0AndRearCache("coldBoot");
            }
            if (activeSession == null && (cachedShellRearCam == null || cachedStockParams == null)) {
                ensureReflectionRearCamShell(inRev ? "cold_boot_in_r" : "cold_boot_fallback");
            }
        }
        notifyVavReadyOnce("cold_boot_ready");
    }

    private static void runPostHandoverPrewarm() {
        if (cam0Prewarmed || !isColdBootPrewarmEnabled() || activeSession != null || isCurrentlyInReverse()) {
            notifyVavReadyOnce("post_handover_skip");
            return;
        }
        warmCamera0AndRearCache("postHandover");
        if (activeSession == null && (cachedShellRearCam == null || cachedStockParams == null)) {
            ensureReflectionRearCamShell("post_handover_fallback");
        }
        notifyVavReadyOnce("post_handover");
    }

    @SuppressWarnings("deprecation")
    private static void warmCamera0AndRearCache(final String tag) {
        if (!isColdBootPrewarmEnabled() || activeSession != null || isCurrentlyInReverse()) {
            return;
        }
        VavLiveGlBridge.runWithCameraHwGuard(new Runnable() {
            @Override
            public void run() {
                if (activeSession != null || isCurrentlyInReverse()) {
                    return;
                }
                long rcMs = -1L;
                boolean rcOk = false;
                long t0 = SystemClock.uptimeMillis();
                IN_INTERNAL.set(Boolean.TRUE);
                RearCamera rc = null;
                try {
                    rc = RearCamera.open();
                    if (rc != null) {
                        RearCamera.Parameters p = rc.getParameters();
                        if (p != null) {
                            cachedShellRearCam = rc;
                            cachedStockParams = p;
                            rcOk = true;
                            rcMs = SystemClock.uptimeMillis() - t0;
                        }
                    }
                } catch (Throwable t) {
                    logBoot(tag + " hw prewarm err: " + t);
                } finally {
                    if (rc != null) {
                        try { rc.release(); } catch (Throwable ignored) {}
                    }
                    IN_INTERNAL.set(Boolean.FALSE);
                }

                if (!cam0Prewarmed && activeSession == null && !isCurrentlyInReverse()) {
                    if (rcOk) {
                        try { Thread.sleep(45L); } catch (InterruptedException ignored) { return; }
                    }
                    if (activeSession != null || isCurrentlyInReverse()) {
                        return;
                    }
                    long tCam0 = SystemClock.uptimeMillis();
                    Camera cam0 = null;
                    try {
                        cam0 = Camera.open(0);
                        if (cam0 != null) {
                            cam0.getParameters();
                            cam0Prewarmed = true;
                            long cam0Ms = SystemClock.uptimeMillis() - tCam0;
                            logBoot(tag + " prewarm ok (rc=" + rcMs + "ms cam0=" + cam0Ms + "ms, cmDis="
                                    + cmControlDisabled + ", up=" + SystemClock.uptimeMillis() + ")");
                        }
                    } catch (Throwable t) {
                        logBoot(tag + " cam0 prewarm err: " + t);
                    } finally {
                        if (cam0 != null) {
                            try { cam0.release(); } catch (Throwable ignored) {}
                        }
                    }
                } else if (rcOk) {
                    logBoot(tag + " prewarm ok (rc=" + rcMs + "ms, hw_cache, up=" + SystemClock.uptimeMillis() + ")");
                }
            }
        }, 45L);
    }

    private static synchronized boolean ensureReflectionRearCamShell(String reason) {
        if (cachedShellRearCam != null && cachedStockParams != null) {
            return true;
        }
        if (!isColdBootPrewarmEnabled()) {
            return false;
        }
        try {
            Class<?> unsafeCls = Class.forName("sun.misc.Unsafe");
            Field f = unsafeCls.getDeclaredField("theUnsafe");
            f.setAccessible(true);
            Object unsafe = f.get(null);
            Method alloc = unsafeCls.getMethod("allocateInstance", Class.class);
            RearCamera shell = (RearCamera) alloc.invoke(unsafe, RearCamera.class);

            Constructor<RearCamera.Parameters> pCtor = RearCamera.Parameters.class.getDeclaredConstructor(RearCamera.class);
            pCtor.setAccessible(true);
            RearCamera.Parameters params = pCtor.newInstance(shell);
            params.setPreviewSize(lastStockW, lastStockH);
            params.setPreviewOverlay(lastOverlayX, lastOverlayY);
            int[] chk = SystemInspector.readSizeFields(params.getPreviewSize());
            if (chk == null || chk[0] <= 0) {
                return false;
            }
            cachedShellRearCam = shell;
            cachedStockParams = params;
            logBoot("coldBoot reflection shell ready (" + reason + ") " + chk[0] + "x" + chk[1]);
            return true;
        } catch (Throwable t) {
            logBoot("coldBoot reflection shell skipped (" + reason + "): " + t);
            return false;
        }
    }

    private static void scheduleGearRPreOpen(final long gearRMs) {
        if (cn7) return;
        if (bgInvalidWhlStreak >= OdometryTracker.CAN_INCOMPAT_THRESHOLD) {
            return;
        }
        if (!isEarlyCameraHandoverCompleted()) {
            return;
        }
        boolean haveCache = (cachedShellRearCam != null && cachedStockParams != null);
        if (activeSession != null || (!haveCache && !isColdBootPrewarmEnabled())) {
            return;
        }
        PREOPEN_EXECUTOR.execute(new Runnable() {
            @Override
            public void run() {
                if (activeSession != null || !isEarlyCameraHandoverCompleted()) {
                    return;
                }
                VavLiveGlBridge.awaitCameraClosed(1200L);
                startPreOpenOnGearR(gearRMs);
            }
        });
    }

    private static void scheduleGearRPreOpenCancel() {
        if (!preOpenedByGearR || stockAdopted) {
            return;
        }
        PREOPEN_EXECUTOR.execute(new Runnable() {
            @Override
            public void run() {
                cancelGearRPreOpenIfUnadopted();
            }
        });
    }

    private static synchronized void cancelGearRPreOpenIfUnadopted() {
        if (preOpenedByGearR && !stockAdopted && activeSession != null) {
            stopEverything("gear_r_preopen_cancelled", false);
        }
    }

    private static synchronized void startPreOpenOnGearR(final long gearRMs) {
        ModContext mod = modCtx;
        if (mod == null || !mod.enabled()) return;
        if (activeSession != null) return;
        if (!isEarlyCameraHandoverCompleted()) return;
        if (cachedShellRearCam == null || cachedStockParams == null) {
            ensureReflectionRearCamShell("gear_r_preopen");
        }
        RearCamera cachedRc = cachedShellRearCam;
        if (cachedRc == null || cachedStockParams == null) return;
        HscanTelemetry hs = sharedHscan;
        if (hs == null || hs.currentGear() != 7) return;

        final Context ctx = loadedApp != null ? loadedApp.context : null;
        final ProbeSession.Config cfg = readConfig(mod);
        if (!DEFAULT_CAPTURE_MODE.equals(cfg.captureMode) || cfg.forceFallbackTest) return;

        setCameraActiveFlag(true);
        if (!isCanLearning()) ReadyBanner.dismiss();
        int[] sz = resolveCaptureSize(cfg, true);
        final ProbeSession sess;
        try {
            sess = new ProbeSession(cfg, ctx, cachedRc, sz[0], sz[1], ImageFormat.YUY2, sharedHscan);
        } catch (Throwable t) {
            logBoot("ProbeSession gear-R preopen err: " + t);
            return;
        }
        lastGearRMs = -1L;
        sess.perf().applyEntryMarks(gearRMs, -1L, -1L, -1L, -1L);
        sess.addEvent("trigger=gear_r_preopen bypass=true");
        activeSession = sess;
        activeCamera = cachedRc;

        // Do not call SplitScreenGuard.onVavStart() or attach the 1780x720 overlay until stock
        // RearCamera.open() confirms reverse (adoptGearRPreOpenAtOpen). This prevents spurious
        // CAN gear==7 glitches from flashing over navigation while driving.
        final VavLiveGlBridge vb = new VavLiveGlBridge();
        if (!vb.start(ctx, sess, cfg, lastOverlayX, lastOverlayY,
                0L, false, true, makeFallbackHandler(sess))) {
            stopEverything("gear_r_preopen_failed", false);
            return;
        }
        vavLiveBridge = vb;
        replacedByStdCam = true;
        glOwnedCamera = false;
        earlyStartedAtOpen = true;
        openBypassedStock = true;
        preOpenedByGearR = true;
        stockAdopted = false;
        cam0Prewarmed = true;
        logBoot("vav_live_gl gear-R preopen active (silent): " + sess.sessionDir().getName());

        MAIN_HANDLER.postDelayed(new Runnable() {
            @Override
            public void run() {
                PREOPEN_EXECUTOR.execute(new Runnable() {
                    @Override
                    public void run() {
                        checkGearRPreOpenGuard(sess);
                    }
                });
            }
        }, PREOPEN_HSCAN_GUARD_MS);
    }

    private static synchronized void checkGearRPreOpenGuard(ProbeSession sess) {
        if (activeSession != sess || !preOpenedByGearR || stockAdopted) return;
        HscanTelemetry hs = sharedHscan;
        if (hs == null || !hs.isConnected() || hs.currentGear() != 7) {
            stopEverything("gear_r_preopen_guard", false);
        }
    }

    private static synchronized RearCamera adoptGearRPreOpenAtOpen(long openInMs) {
        if (!preOpenedByGearR || stockAdopted) return null;
        ProbeSession sess = activeSession;
        VavLiveGlBridge vb = vavLiveBridge;
        RearCamera cachedRc = cachedShellRearCam;
        if (sess == null || !sess.isActive() || vb == null || cachedRc == null) {
            return null;
        }
        stockAdopted = true;
        pendingOpenOutMs = openInMs;
        sess.perf().applyEntryMarks(-1L, openInMs, pendingOpenOutMs, -1L, -1L);
        sess.addEvent("open.before adopted_gear_r_preopen");
        Context ctx = loadedApp != null ? loadedApp.context : null;
        SplitScreenGuard.onVavStart(ctx, sess);
        vb.attachOverlayWindow(ctx, sess, sess.config(), lastOverlayX, lastOverlayY,
                true, makeFallbackHandler(sess));
        return cachedRc;
    }

    private static synchronized boolean startLiveAtOpen(RearCamera rc, boolean releaseStockCam, String trigger) {
        ModContext mod = modCtx;
        if (mod == null || !mod.enabled()) return false;
        stopEverything("restart_" + trigger, false);

        Context ctx = loadedApp != null ? loadedApp.context : null;
        final ProbeSession.Config cfg = readConfig(mod);
        if (!DEFAULT_CAPTURE_MODE.equals(cfg.captureMode)) return false;

        setCameraActiveFlag(true);
        if (!isCanLearning()) ReadyBanner.dismiss();
        int[] sz = resolveCaptureSize(cfg, true);
        final ProbeSession sess;
        try {
            sess = new ProbeSession(cfg, ctx, rc, sz[0], sz[1], ImageFormat.YUY2, sharedHscan);
        } catch (Throwable t) {
            logBoot("ProbeSession early init err: " + t);
            return false;
        }
        long refMs = pendingOpenInMs > 0L ? pendingOpenInMs : SystemClock.uptimeMillis();
        long gearR = lastGearRMs;
        if (gearR <= 0L || (refMs - gearR) > 5000L) {
            gearR = -1L;
        }
        lastGearRMs = -1L;
        sess.perf().applyEntryMarks(gearR, pendingOpenInMs, pendingOpenOutMs, -1L, -1L);
        sess.addEvent("trigger=" + trigger + " bypass=" + !releaseStockCam);
        activeSession = sess;
        activeCamera = rc;

        if (releaseStockCam) {
            IN_INTERNAL.set(Boolean.TRUE);
            try {
                rc.release();
                logBoot("released stock RearCamera(0) for early VavLiveGl");
            } catch (Throwable t) {
                logBoot("stock RearCamera release err: " + t);
            } finally {
                IN_INTERNAL.set(Boolean.FALSE);
            }
        }

        SplitScreenGuard.onVavStart(ctx, sess);
        VavLiveGlBridge vb = new VavLiveGlBridge();
        if (vb.start(ctx, sess, cfg, lastOverlayX, lastOverlayY,
                releaseStockCam ? 35L : 0L, true, makeFallbackHandler(sess))) {
            vavLiveBridge = vb;
            replacedByStdCam = true;
            glOwnedCamera = false;
            earlyStartedAtOpen = true;
            cam0Prewarmed = true;
            logBoot("vav_live_gl early active (" + trigger + "): " + sess.sessionDir().getName());
            return true;
        }
        stopEverything("early_start_failed", false);
        return false;
    }

    /**
     * Returns true if stock RearCamera.startPreview() should be skipped.
     */
    private static synchronized boolean startModeOnPreview(RearCamera cam, String trigger) {
        ModContext mod = modCtx;
        if (mod == null || !mod.enabled()) {
            logBoot("skip start (" + trigger + "): mod disabled");
            return false;
        }

        // Preserve pending redirected RearCamera(1/2) opened just milliseconds ago in open().
        boolean keepIdOpen = (cam != null && cam == id1OpenedCamera && id1OpenedId > 0);
        stopEverything("restart_" + trigger, keepIdOpen);

        Context ctx = loadedApp != null ? loadedApp.context : null;
        final ProbeSession.Config cfg = readConfig(mod);
        VavLiveGlBridge liveBridge = null;
        if (DEFAULT_CAPTURE_MODE.equals(cfg.captureMode)) {
            liveBridge = new VavLiveGlBridge();
            if (cfg.cn7StockUi && (!liveBridge.prepareCn7Host() || lastOverlayX != 140
                    || lastOverlayY != 0 || lastStockW != 1140 || lastStockH != 720)) {
                logBoot("cn7_stock_passthrough: unsupported RearCamera host or layout");
                return false;
            }
        }
        setCameraActiveFlag(true);
        if (!isCanLearning()) ReadyBanner.dismiss();
        final boolean liveMode = DEFAULT_CAPTURE_MODE.equals(cfg.captureMode);

        int[] sz = resolveCaptureSize(cfg, liveMode);
        int w = sz[0];
        int h = sz[1];
        int fmt = ImageFormat.YUY2;
        String savedDiag = liveMode ? "" : SystemInspector.collect(ctx, cam);

        final ProbeSession sess;
        try {
            sess = new ProbeSession(cfg, ctx, cam, w, h, fmt, sharedHscan);
        } catch (Throwable t) {
            logBoot("ProbeSession init err: " + t);
            setCameraActiveFlag(false);
            return false;
        }
        long startIn = pendingStartInMs > 0L ? pendingStartInMs : SystemClock.uptimeMillis();
        long gearR = lastGearRMs;
        if (gearR <= 0L || (startIn - gearR) > 5000L) {
            gearR = -1L;
        }
        lastGearRMs = -1L;
        sess.perf().applyEntryMarks(gearR, pendingOpenInMs, pendingOpenOutMs, startIn, -1L);
        if (savedDiag.length() > 0) {
            sess.setSystemDiagSnapshot(savedDiag);
        }
        sess.addEvent("trigger=" + trigger + " idOpened=" + id1OpenedId);
        activeSession = sess;

        if ("telemetry_only".equals(cfg.captureMode)) {
            sess.setActiveCallbackKind("telemetry_only");
            sess.requestSurfaceFlingerDumpAsync();
            logBoot("session started in telemetry_only: " + sess.sessionDir().getName());
            return false;
        }

        if (liveMode) {
            IN_INTERNAL.set(Boolean.TRUE);
            try {
                cam.release();
                if (cfg.cn7StockUi) releasedCn7Camera = cam;
                logBoot("released stock RearCamera(0) for VavLiveGl");
            } catch (Throwable t) {
                logBoot("stock RearCamera release err: " + t);
                if (cfg.cn7StockUi) {
                    stopEverything("cn7_oem_release_failed", false);
                    return false;
                }
            } finally {
                IN_INTERNAL.set(Boolean.FALSE);
            }

            if (!cfg.cn7StockUi) SplitScreenGuard.onVavStart(ctx, sess);
            VavLiveGlBridge vb = liveBridge;
            vavLiveBridge = vb;
            replacedByStdCam = true;
            glOwnedCamera = false;
            try {
                if (vb.start(ctx, sess, cfg, lastOverlayX, lastOverlayY, 35L, true, makeFallbackHandler(sess))) {
                    logBoot("vav_live_gl active: " + sess.sessionDir().getName());
                    return true;
                }
            } catch (Throwable t) {
                logBoot("preview bridge start err: " + t);
            }
            restoreStockDirectDisplay(sess, "vav_live_start_failed");
            return true;
        }

        if ("rearcam_id1_gl".equals(cfg.captureMode) || "rearcam_id2_gl".equals(cfg.captureMode)) {
            final int targetId = "rearcam_id2_gl".equals(cfg.captureMode) ? 2 : 1;
            RearCamera targetCam = (cam == id1OpenedCamera && id1OpenedId == targetId) ? cam : null;
            if (targetCam == null) {
                IN_INTERNAL.set(Boolean.TRUE);
                try {
                    if (cam != null) {
                        try { cam.release(); } catch (Throwable ignored) {}
                    }
                    targetCam = RearCamera.open(targetId);
                    if (targetCam != null) {
                        id1OpenedCamera = targetCam;
                        id1OpenedId = targetId;
                        activeCamera = targetCam;
                        sess.addEvent("rearcam_late_open id=" + targetId);
                    }
                } catch (Throwable t) {
                    sess.addEvent("rearcam_late_open_err id=" + targetId + ": " + t);
                    logBoot("rearcam late open(" + targetId + ") err: " + t);
                } finally {
                    IN_INTERNAL.set(Boolean.FALSE);
                }
            }
            if (targetCam == null) {
                restoreStockDirectDisplay(sess, "rearcam_open" + targetId + "_null");
                return true;
            }

            final RearCamera camForGl = targetCam;
            RearCamId1GlBridge gb = new RearCamId1GlBridge();
            boolean started = gb.start(ctx, camForGl, sess, cfg,
                    lastOverlayX, lastOverlayY, lastStockW, lastStockH,
                    new RearCamId1GlBridge.PreviewStarter() {
                        @Override
                        public void onSurfaceTextureReady(RearCamera c, SurfaceTexture st) throws Throwable {
                            IN_INTERNAL.set(Boolean.TRUE);
                            try {
                                applyRearCameraPreviewSize(c, cfg.previewSize, sess);
                                invokeRearCameraSetPreviewTexture(c, st);
                                c.startPreview();
                            } finally {
                                IN_INTERNAL.set(Boolean.FALSE);
                            }
                        }
                    },
                    new RearCamId1GlBridge.FallbackHandler() {
                        @Override
                        public void onFallback(String reason) {
                            restoreStockDirectDisplay(sess, reason);
                        }
                    });
            if (started) {
                glBridge = gb;
                glRearCam = camForGl;
                glOwnedCamera = true;
                replacedByStdCam = false;
                logBoot("rearcam_id" + targetId + "_gl bridge started: " + sess.sessionDir().getName());
                return true;
            }
            restoreStockDirectDisplay(sess, "gl_bridge_start_false");
            return true;
        }

        // Standard android.hardware.Camera(0 or 1) replace
        int stdId = "camera_id1_replace".equals(cfg.captureMode) ? 1 : 0;
        IN_INTERNAL.set(Boolean.TRUE);
        try {
            cam.release();
            logBoot("released stock RearCamera(0) for Camera(" + stdId + ") capture");
        } catch (Throwable t) {
            logBoot("stock RearCamera release err: " + t);
        } finally {
            IN_INTERNAL.set(Boolean.FALSE);
        }

        StdCameraBridge sb = new StdCameraBridge();
        if (sb.start(ctx, sess, cfg, stdId, lastOverlayX, lastOverlayY, lastStockW, lastStockH,
                new StdCameraBridge.FallbackHandler() {
                    @Override
                    public void onFallback(String reason) {
                        restoreStockDirectDisplay(sess, reason);
                    }
                })) {
            stdBridge = sb;
            replacedByStdCam = true;
            glOwnedCamera = false;
            logBoot(cfg.captureMode + " active: " + sess.sessionDir().getName());
            return true;
        }

        restoreStockDirectDisplay(sess, "std_cam_open_failed");
        return true;
    }

    private static void invokeRearCameraSetPreviewTexture(RearCamera c, SurfaceTexture st) throws Throwable {
        try {
            c.setPreviewTexture(st);
        } catch (IllegalAccessError directErr) {
            try {
                Method m = c.getClass().getDeclaredMethod("setPreviewTexture", SurfaceTexture.class);
                m.setAccessible(true);
                m.invoke(c, st);
            } catch (NoSuchMethodException e2) {
                Method m = c.getClass().getDeclaredMethod("setPreviewTexture", RearCamera.class, SurfaceTexture.class);
                m.setAccessible(true);
                m.invoke(null, c, st);
            }
        } catch (NoSuchMethodError directErr) {
            try {
                Method m = c.getClass().getDeclaredMethod("setPreviewTexture", SurfaceTexture.class);
                m.setAccessible(true);
                m.invoke(c, st);
            } catch (NoSuchMethodException e2) {
                Method m = c.getClass().getDeclaredMethod("setPreviewTexture", RearCamera.class, SurfaceTexture.class);
                m.setAccessible(true);
                m.invoke(null, c, st);
            }
        }
    }

    private static void applyRearCameraPreviewSize(RearCamera c, String pref, ProbeSession sess) {
        int[] req = VavCalibration.resolvePreviewSize(pref, SystemInspector.boardPlatform());
        if (c == null || req == null) return;
        int rw = req[0];
        int rh = req[1];
        try {
            RearCamera.Parameters p = c.getParameters();
            if (p != null) {
                p.setPreviewSize(rw, rh);
                c.setParameters(p);
                sess.addEvent("rearcam_gl_set_size=" + rw + "x" + rh);
            }
        } catch (Throwable t) {
            sess.addEvent("rearcam_gl_set_size_err=" + t);
        }
    }

    private static synchronized void restoreStockDirectDisplay(ProbeSession expectedSess, String reason) {
        if (expectedSess == null || activeSession != expectedSess || !expectedSess.isActive()) {
            return;
        }
        expectedSess.markFallbackTriggered();
        expectedSess.addEvent("restoring_stock_dd reason=" + reason);
        logBoot("restoring stock RearCamera Direct Display reason=" + reason);

        RearCamera oldGl = glRearCam;
        glRearCam = null;
        if (oldGl != null) {
            IN_INTERNAL.set(Boolean.TRUE);
            try { oldGl.stopPreview(); } catch (Throwable ignored) {}
            try { oldGl.release(); } catch (Throwable ignored) {}
            IN_INTERNAL.set(Boolean.FALSE);
        }

        stopCaptureBridges();
        SplitScreenGuard.onVavStop();
        boolean closed = VavLiveGlBridge.awaitCameraClosed(1500L);
        expectedSess.addEvent("stock_dd_await_close ok=" + closed);

        glOwnedCamera = false;
        earlyStartedAtOpen = false;
        openBypassedStock = false;
        preOpenedByGearR = false;
        stockAdopted = false;
        id1OpenedCamera = null;
        id1OpenedId = -1;

        IN_INTERNAL.set(Boolean.TRUE);
        try {
            RearCamera fb = null;
            Throwable openErr = null;
            for (int attempt = 0; attempt < 2; attempt++) {
                try {
                    fb = RearCamera.open();
                    if (fb != null) break;
                } catch (Throwable t) {
                    openErr = t;
                }
                if (attempt == 0) {
                    expectedSess.addEvent("stock_dd_open_retry");
                    try { Thread.sleep(200L); } catch (InterruptedException ignored) {}
                    VavLiveGlBridge.awaitCameraClosed(800L);
                }
            }
            if (fb == null && openErr != null) {
                throw openErr;
            }
            if (fb != null) {
                try {
                    RearCamera.Parameters p = fb.getParameters();
                    if (p != null) {
                        p.setPreviewSize(lastStockW, lastStockH);
                        p.setPreviewOverlay(lastOverlayX, lastOverlayY);
                        fb.setParameters(p);
                    }
                } catch (Throwable ignored) {}
                fb.startPreview();
                fallbackRearCam = fb;
                replacedByStdCam = true;
                expectedSess.setActiveCallbackKind("fallback_stock_dd");
                expectedSess.addEvent("stock_dd_restored " + lastStockW + "x" + lastStockH + "@" + lastOverlayX + "," + lastOverlayY);
                logBoot("stock fallback RearCamera.startPreview() restored");
            } else {
                expectedSess.addEvent("stock_dd_restore_open_null");
            }
        } catch (Throwable t) {
            expectedSess.addEvent("stock_dd_restore_err: " + t);
            logBoot("stock fallback RearCamera restore err: " + t);
        } finally {
            IN_INTERNAL.set(Boolean.FALSE);
        }
    }

    static synchronized void cn7HostDetached(ProbeSession expected) {
        if (cn7 && activeSession == expected && vavLiveBridge != null) {
            stopEverything("cn7_stock_window_detached", false);
        }
    }

    static void checkCn7Exit(final ProbeSession expected) {
        MAIN_HANDLER.post(new Runnable() {
            public void run() {
                synchronized (RearCameraHooks.class) {
                    HscanTelemetry hs = sharedHscan;
                    if (!cn7 || activeSession != expected || !expected.isActive()
                            || vavLiveBridge == null || hs == null) return;
                    int stock = safeGear();
                    if (expected.canEndCn7Preview(hs.currentGear(), stock, SystemClock.uptimeMillis())) {
                        stopEverything("cn7_drive_stock_off", false);
                    }
                }
            }
        });
    }

    private static synchronized void stopEverything(String reason, boolean keepPendingIdOpen) {
        reverseUiOpen = false;
        if (!isCanLearning()) ReadyBanner.dismiss();
        RearCamera oldGl = glRearCam;
        glRearCam = null;
        if (oldGl != null) {
            IN_INTERNAL.set(Boolean.TRUE);
            try { oldGl.stopPreview(); } catch (Throwable ignored) {}
            try { oldGl.release(); } catch (Throwable ignored) {}
            IN_INTERNAL.set(Boolean.FALSE);
        }

        stopCaptureBridges();
        SplitScreenGuard.onVavStop();
        RearCamera fb = fallbackRearCam;
        if (fb != null) {
            fallbackRearCam = null;
            IN_INTERNAL.set(Boolean.TRUE);
            try { fb.stopPreview(); } catch (Throwable ignored) {}
            try { fb.release(); } catch (Throwable ignored) {}
            IN_INTERNAL.set(Boolean.FALSE);
        }
        replacedByStdCam = false;
        glOwnedCamera = false;
        earlyStartedAtOpen = false;
        openBypassedStock = false;
        preOpenedByGearR = false;
        stockAdopted = false;
        if (!keepPendingIdOpen) {
            id1OpenedCamera = null;
            id1OpenedId = -1;
        }

        ProbeSession s = activeSession;
        if (s != null) {
            activeSession = null;
            s.stop(reason);
            logBoot("session stopped (" + reason + "): " + s.sessionDir().getName());
            if (s.isPersistSession()) {
                logBoot(s.perf().oneLineBootSummary(s.config().captureMode, s.width(), s.height(), s.format(), s.durationMs()));
            }
        }
        if (!keepPendingIdOpen) {
            setCameraActiveFlag(false);
        }
        if (AUTO_CAL.isDirty()) {
            lastAutoCalSaveMs = SystemClock.uptimeMillis();
            FLAG_EXECUTOR.execute(new Runnable() {
                @Override
                public void run() {
                    if (AUTO_CAL.saveToFile(AUTO_CAL_FILE)) {
                        logBoot("saved " + AUTO_CAL.summary());
                    }
                }
            });
        }
    }

    private static void stopCaptureBridges() {
        VavLiveGlBridge vb = vavLiveBridge;
        if (vb != null) {
            vavLiveBridge = null;
            vb.stop();
        }
        RearCamId1GlBridge gb = glBridge;
        if (gb != null) {
            glBridge = null;
            gb.stop();
        }
        StdCameraBridge sb = stdBridge;
        if (sb != null) {
            stdBridge = null;
            sb.stop();
        }
    }

    private static ProbeSession.Config readConfig(ModContext mod) {
        ProbeSession.Config cfg = new ProbeSession.Config();
        VehicleProfile baseVp = activeProfile != null ? activeProfile : VehicleProfile.NIRO_EV;
        VehicleProfile vp = CalibrationOverride.loadCached(baseVp);
        if (vp.isOverride) {
            String sig = String.format(Locale.US, "%s:%.2f:%.2f:%.3f:%.3f",
                    vp.id, vp.pitchDeg, vp.yawDeg, vp.camZ, vp.camX);
            if (!sig.equals(lastCalOverrideSig)) {
                lastCalOverrideSig = sig;
                logBoot("cal_override active for " + vp.id
                        + " pitch=" + vp.pitchDeg + " yaw=" + vp.yawDeg
                        + " camZ=" + vp.camZ + " camX=" + vp.camX);
            }
        } else if (lastCalOverrideSig.length() > 0) {
            lastCalOverrideSig = "";
        }
        cfg.vehicleProfile = vp;
        cfg.canProfileMode = normalizeCanProfileMode(mod.settingString("can_profile_mode", "auto"));
        cfg.canAutoDetect = "auto".equals(cfg.canProfileMode) && !cn7;
        cfg.learnedCanProfile = learnedCanProfile;
        cfg.captureMode = mod.settingString("capture_mode", DEFAULT_CAPTURE_MODE);
        cfg.previewSize = mod.settingString("preview_size", "default");
        cfg.layoutMode = mod.settingString("layout_mode", "split_1140_640");
        cfg.overlayLayer = mod.settingString("overlay_layer", "rear_camera");
        cfg.cameraLatencyMs = parseIntSafe(mod.settingString("camera_latency_ms", "60"), 60);
        cfg.steerRatioMode = mod.settingString("steer_ratio", "auto").trim();
        if ("auto".equalsIgnoreCase(cfg.steerRatioMode)) {
            cfg.steerRatioMode = "auto";
            cfg.effectiveSteerRatio = AUTO_CAL.effectiveSteerRatio();
            cfg.steerAutoLearned = AUTO_CAL.hasLearnedRatio();
        } else {
            double manualSr = parseDoubleSafe(cfg.steerRatioMode, vp.defaultSteerRatio);
            cfg.effectiveSteerRatio = Math.max(10.5, Math.min(17.5, manualSr));
            cfg.steerAutoLearned = false;
        }
        cfg.sasZeroCal = mod.settingBoolean("sas_zero_cal", true);
        cfg.effectiveSasOffsetDeg = cfg.sasZeroCal ? AUTO_CAL.effectiveSasOffsetDeg() : 0.0;
        int wPct = parseIntSafe(mod.settingString("wheel_diff_weight", "45"), 45);
        cfg.wheelDiffWeightPct = Math.max(0, Math.min(85, wPct));
        double yOff = parseDoubleSafe(mod.settingString("yaw_offset_deg", "-2.0"), VavCalibration.DEFAULT_YAW_OFFSET_DEG);
        cfg.yawOffsetDeg = Math.max(-5.0, Math.min(5.0, yOff));
        double pOff = parseDoubleSafe(mod.settingString("pitch_offset_deg", "+2.0"), VavCalibration.DEFAULT_PITCH_OFFSET_DEG);
        cfg.pitchOffsetDeg = Math.max(-4.0, Math.min(4.0, pOff));
        cfg.previewFormat = mod.settingString("preview_format", "default");
        cfg.liveRearWedge = mod.settingBoolean("live_rear_wedge", true);
        cfg.showHudBadge = mod.settingBoolean("show_hud_badge", true);
        cfg.recordVideo = mod.settingBoolean("record_video", false);
        cfg.autoFallback = mod.settingBoolean("auto_fallback", true);
        cfg.cn7StockUi = cn7 && DEFAULT_CAPTURE_MODE.equals(cfg.captureMode);
        if (cfg.cn7StockUi) {
            cfg.layoutMode = "split_1140_640";
            cfg.overlayLayer = "stock_ui";
            cfg.autoFallback = true;
        }
        cfg.coldBootPrewarm = mod.settingBoolean("cold_boot_prewarm", true);
        cfg.showReadyNotice = mod.settingBoolean("show_ready_notice", true);
        cfg.debugLogging = mod.settingBoolean("debug_logging", false);
        cfg.forceFallbackTest = mod.settingBoolean("force_fallback_test", false);
        cfg.targetFps = parseIntSafe(mod.settingString("target_fps", "10"), 10);
        cfg.maxDurationSec = parseIntSafe(mod.settingString("max_duration_sec", "90"), 90);
        cfg.maxSessionMb = parseIntSafe(mod.settingString("max_session_mb", "40"), 40);
        cfg.dumpRawFrames = mod.settingBoolean("dump_raw_frames", true);
        cfg.enableHscan = mod.settingBoolean("enable_hscan", true);
        BootLogger.setFileLoggingEnabled(cfg.debugLogging || !DEFAULT_CAPTURE_MODE.equals(cfg.captureMode));
        return cfg;
    }

    private static void setCameraActiveFlag(final boolean active) {
        if (active) {
            VavVideoRecorder.cancelPendingUsbWatch();
        }
        FLAG_EXECUTOR.execute(new Runnable() {
            @Override
            public void run() {
                try {
                    File f = new File(CAMERA_ACTIVE_FLAG);
                    if (active) {
                        File parent = f.getParentFile();
                        if (parent != null && !parent.exists()) {
                            parent.mkdirs();
                        }
                        FileOutputStream fos = new FileOutputStream(f, false);
                        try {
                            fos.write((android.os.Process.myPid() + "\n").getBytes("US-ASCII"));
                        } finally {
                            fos.close();
                        }
                        f.setReadable(true, false);
                    } else if (f.exists()) {
                        f.delete();
                    }
                } catch (Throwable ignored) {
                }
            }
        });
    }

    private static int parseIntSafe(String s, int def) {
        try {
            return Integer.parseInt(s.trim());
        } catch (Throwable ignored) {
            return def;
        }
    }

    private static double parseDoubleSafe(String s, double def) {
        try {
            double v = Double.parseDouble(s.trim());
            return Double.isNaN(v) || Double.isInfinite(v) ? def : v;
        } catch (Throwable ignored) {
            return def;
        }
    }

    private static boolean tryHook(Class<?> cls, String name, Object... argsAndCb) {
        try {
            Hooks.findAndHookMethod(cls, name, argsAndCb);
            return true;
        } catch (Throwable t) {
            logBoot("hook failed " + cls.getSimpleName() + "." + name + ": " + t);
            return false;
        }
    }

    private static int safeGear() {
        try { return RearCamera.getGearStatus(); } catch (Throwable t) { return -99; }
    }

    private static int safeCamType() {
        try { return RearCamera.getCameraType(); } catch (Throwable t) { return -99; }
    }

    public static void logBoot(String msg) {
        ModContext m = modCtx;
        if (m != null) {
            m.log(msg);
        }
        BootLogger.log(msg);
    }
}
