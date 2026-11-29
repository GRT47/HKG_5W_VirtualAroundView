package dev.hkgvav.probe;

import android.content.Context;
import android.os.Handler;
import android.os.Looper;
import hmgapi.hook.Hooks;
import hmgapi.hook.MethodHook;
import java.lang.reflect.Method;

/**
 * Suppresses Gen5W right split-screen media/widgets while VAV split-screen is active,
 * blocks external R<->D re-open calls via HMG-API hooks on SplitScreenManager, and
 * restores the user's previous split-screen state after VAV exits.
 */
public final class SplitScreenGuard {
    private static final ThreadLocal<Boolean> IN_SPLIT_INTERNAL = new ThreadLocal<Boolean>() {
        @Override
        protected Boolean initialValue() {
            return Boolean.FALSE;
        }
    };

    private static final Object LOCK = new Object();
    private static final Handler WORKER_HANDLER;
    static {
        // Dedicated single Looper thread prevents Binder IPC from ever blocking the UI/hook thread.
        final Handler[] holder = new Handler[1];
        Thread t = new Thread(new Runnable() {
            @Override
            public void run() {
                Looper.prepare();
                synchronized (holder) {
                    holder[0] = new Handler();
                    holder.notifyAll();
                }
                Looper.loop();
            }
        }, "vav-split-guard");
        t.setDaemon(true);
        t.start();
        synchronized (holder) {
            while (holder[0] == null) {
                try {
                    holder.wait();
                } catch (InterruptedException ignored) {
                    break;
                }
            }
        }
        WORKER_HANDLER = holder[0];
    }

    private static volatile boolean hooksInstalled;
    private static volatile boolean suppressing;
    private static volatile boolean hasSavedState;
    private static volatile boolean restoreUserSplitOn;
    private static volatile Context activeContext;
    private static volatile ProbeSession activeSession;
    private static volatile int blockedCalls;
    private static volatile int resuppressedCount;
    private static boolean loggedInitialHide;

    private static final Runnable POLL_RUNNABLE = new Runnable() {
        @Override
        public void run() {
            if (!suppressing) return;
            enforceSuppressed(true);
            if (suppressing && WORKER_HANDLER != null) {
                WORKER_HANDLER.postDelayed(this, 350L);
            }
        }
    };

    private static final Runnable GEAR_CHECK_RUNNABLE = new Runnable() {
        @Override
        public void run() {
            if (suppressing) {
                enforceSuppressed(true);
            }
        }
    };

    private static final Runnable DELAYED_RESTORE_RUNNABLE = new Runnable() {
        @Override
        public void run() {
            if (suppressing) return;
            restoreIfNeeded();
        }
    };

    private SplitScreenGuard() {
    }

    public static void installHooks(ClassLoader cl) {
        if (hooksInstalled || cl == null) return;
        hooksInstalled = true;
        try {
            Class<?> ssmCls = Hooks.findClass("com.hkmc.split.manager.SplitScreenManager", cl);
            MethodHook blockWhenActive = new MethodHook() {
                @Override
                protected void beforeHookedMethod(Param param) {
                    if (Boolean.TRUE.equals(IN_SPLIT_INTERNAL.get())) return;
                    if (!suppressing) return;
                    if (param.args != null && param.args.length > 0 && Boolean.TRUE.equals(param.args[0])) {
                        blockedCalls++;
                        param.setResult(Boolean.TRUE);
                    }
                }
            };
            tryHook(ssmCls, "requestSplitScreenOn", blockWhenActive, boolean.class, boolean.class);
            tryHook(ssmCls, "requestSplitScreenOn", blockWhenActive, boolean.class, boolean.class, boolean.class);
            tryHook(ssmCls, "requestSplitButton", blockWhenActive, boolean.class);
            RearCameraHooks.logBoot("SplitScreenGuard hooks installed");
        } catch (Throwable t) {
            RearCameraHooks.logBoot("SplitScreenGuard hooks unavailable: " + t);
        }
    }

    private static void tryHook(Class<?> cls, String name, MethodHook cb, Class<?>... argTypes) {
        try {
            Object[] combined = new Object[argTypes.length + 1];
            System.arraycopy(argTypes, 0, combined, 0, argTypes.length);
            combined[argTypes.length] = cb;
            Hooks.findAndHookMethod(cls, name, combined);
        } catch (Throwable ignored) {
        }
    }

    public static void onVavStart(Context ctx, ProbeSession sess) {
        synchronized (LOCK) {
            activeContext = ctx;
            activeSession = sess;
            suppressing = true;
            loggedInitialHide = false;
            blockedCalls = 0;
            resuppressedCount = 0;
        }
        if (WORKER_HANDLER != null) {
            WORKER_HANDLER.removeCallbacks(DELAYED_RESTORE_RUNNABLE);
            WORKER_HANDLER.removeCallbacks(POLL_RUNNABLE);
            WORKER_HANDLER.removeCallbacks(GEAR_CHECK_RUNNABLE);
            WORKER_HANDLER.post(new Runnable() {
                @Override
                public void run() {
                    if (suppressing) {
                        enforceSuppressed(false);
                    }
                }
            });
            WORKER_HANDLER.postDelayed(POLL_RUNNABLE, 350L);
        }
    }

    public static void onGearChanged(int newGear) {
        if (!suppressing || WORKER_HANDLER == null) return;
        WORKER_HANDLER.post(GEAR_CHECK_RUNNABLE);
        WORKER_HANDLER.postDelayed(GEAR_CHECK_RUNNABLE, 150L);
        WORKER_HANDLER.postDelayed(GEAR_CHECK_RUNNABLE, 450L);
    }

    public static void onVavStop() {
        ProbeSession sess;
        int blk;
        int resup;
        synchronized (LOCK) {
            sess = activeSession;
            blk = blockedCalls;
            resup = resuppressedCount;
            suppressing = false;
            activeSession = null;
        }
        if (sess != null) {
            sess.addEvent("vav_split_stats blocked=" + blk + " resuppressed=" + resup);
        }
        if (WORKER_HANDLER != null) {
            WORKER_HANDLER.removeCallbacks(POLL_RUNNABLE);
            WORKER_HANDLER.removeCallbacks(GEAR_CHECK_RUNNABLE);
            WORKER_HANDLER.removeCallbacks(DELAYED_RESTORE_RUNNABLE);
            WORKER_HANDLER.postDelayed(DELAYED_RESTORE_RUNNABLE, 200L);
        }
    }

    private static void enforceSuppressed(boolean fromWatch) {
        Context ctx = activeContext;
        if (ctx == null || !suppressing) return;
        try {
            Object mgr = getSplitManager(ctx);
            if (mgr == null) return;

            if (!hasSavedState) {
                boolean userOn = readUserSplitState(mgr);
                restoreUserSplitOn = userOn;
                hasSavedState = true;
            }

            if (fromWatch) {
                boolean isOn = callBoolNoArg(mgr, "isSplitScreenOn", false);
                boolean btnOn = callBoolNoArg(mgr, "isSplitButtonOn", false);
                if (!isOn && !btnOn) {
                    return;
                }
                resuppressedCount++;
            }

            IN_SPLIT_INTERNAL.set(Boolean.TRUE);
            boolean ok = false;
            try {
                ok = callHideSplit(mgr);
                callRequestSplitButton(mgr, false);
            } finally {
                IN_SPLIT_INTERNAL.set(Boolean.FALSE);
            }

            if (!loggedInitialHide) {
                loggedInitialHide = true;
                ProbeSession s = activeSession;
                if (s != null) {
                    s.addEvent("vav_split_hide userOn=" + restoreUserSplitOn + " ok=" + ok);
                }
            }
        } catch (Throwable t) {
            if (!loggedInitialHide) {
                loggedInitialHide = true;
                ProbeSession s = activeSession;
                if (s != null) {
                    s.addEvent("vav_split_hide err=" + t);
                }
            }
        }
    }

    private static void restoreIfNeeded() {
        boolean shouldRestore;
        Context ctx;
        synchronized (LOCK) {
            if (suppressing) return;
            shouldRestore = hasSavedState && restoreUserSplitOn;
            hasSavedState = false;
            restoreUserSplitOn = false;
            ctx = activeContext;
        }
        if (!shouldRestore || ctx == null) return;
        try {
            Object mgr = getSplitManager(ctx);
            if (mgr == null) return;
            IN_SPLIT_INTERNAL.set(Boolean.TRUE);
            try {
                if (!invokeMethod(mgr, "requestSplitScreenOn",
                        new Class<?>[]{boolean.class, boolean.class, boolean.class},
                        new Object[]{Boolean.TRUE, Boolean.FALSE, Boolean.FALSE})) {
                    invokeMethod(mgr, "requestSplitScreenOn",
                            new Class<?>[]{boolean.class, boolean.class},
                            new Object[]{Boolean.TRUE, Boolean.FALSE});
                }
                callRequestSplitButton(mgr, true);
            } finally {
                IN_SPLIT_INTERNAL.set(Boolean.FALSE);
            }
        } catch (Throwable ignored) {
        }
    }

    private static Object getSplitManager(Context ctx) throws Exception {
        Class<?> cls = Class.forName("com.hkmc.split.manager.SplitScreenManager", false, ctx.getClassLoader());
        Method getInst = cls.getMethod("getInstance", Context.class);
        return getInst.invoke(null, ctx);
    }

    private static boolean readUserSplitState(Object mgr) {
        try {
            Method m = mgr.getClass().getMethod("isSSUserOn");
            return Boolean.TRUE.equals(m.invoke(mgr));
        } catch (Throwable ignored) {
        }
        return callBoolNoArg(mgr, "isSplitScreenOn", false);
    }

    private static boolean callBoolNoArg(Object mgr, String name, boolean def) {
        try {
            Method m = mgr.getClass().getMethod(name);
            return Boolean.TRUE.equals(m.invoke(mgr));
        } catch (Throwable ignored) {
            return def;
        }
    }

    private static boolean callHideSplit(Object mgr) {
        if (invokeMethod(mgr, "requestSplitScreenOn",
                new Class<?>[]{boolean.class, boolean.class, boolean.class},
                new Object[]{Boolean.FALSE, Boolean.FALSE, Boolean.FALSE})) {
            return true;
        }
        return invokeMethod(mgr, "requestSplitScreenOn",
                new Class<?>[]{boolean.class, boolean.class},
                new Object[]{Boolean.FALSE, Boolean.FALSE});
    }

    private static void callRequestSplitButton(Object mgr, boolean on) {
        invokeMethod(mgr, "requestSplitButton", new Class<?>[]{boolean.class}, new Object[]{Boolean.valueOf(on)});
    }

    private static boolean invokeMethod(Object target, String name, Class<?>[] types, Object[] args) {
        try {
            Method m = target.getClass().getMethod(name, types);
            Object res = m.invoke(target, args);
            return !(res instanceof Boolean) || Boolean.TRUE.equals(res);
        } catch (Throwable ignored) {
            return false;
        }
    }
}
