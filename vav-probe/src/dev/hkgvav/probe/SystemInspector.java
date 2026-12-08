package dev.hkgvav.probe;

import android.content.Context;
import android.hardware.Camera;
import android.hardware.RearCamera;
import android.hardware.Sensor;
import android.hardware.SensorManager;
import android.os.Build;
import android.os.IBinder;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.List;
import java.util.Locale;

/**
 * Collects one-shot system, sensor, PGS, RearCamera, and standard Camera diagnostic info safely.
 */
public final class SystemInspector {
    private static volatile String cachedBoardPlatform;
    private static volatile String cachedBuildProduct;

    private SystemInspector() {
    }

    public static String buildProduct() {
        String cached = cachedBuildProduct;
        if (cached != null) {
            return cached;
        }
        String prod = getProp("ro.build.product");
        cached = (prod == null) ? "" : prod.trim();
        cachedBuildProduct = cached;
        return cached;
    }

    public static VehicleProfile detectVehicleProfile() {
        return VehicleProfile.forDevice(buildProduct(), boardPlatform());
    }

    public static String boardPlatform() {
        String cached = cachedBoardPlatform;
        if (cached != null) {
            return cached;
        }
        String plat = getProp("ro.board.platform");
        if (plat == null || plat.trim().isEmpty()) {
            plat = Build.HARDWARE;
        }
        cached = (plat == null) ? "" : plat.trim();
        cachedBoardPlatform = cached;
        return cached;
    }

    public static int[] readSizeFields(Object sizeObj) {
        if (sizeObj == null) {
            return null;
        }
        try {
            Class<?> c = sizeObj.getClass();
            Field wf = c.getDeclaredField("width");
            Field hf = c.getDeclaredField("height");
            wf.setAccessible(true);
            hf.setAccessible(true);
            return new int[] { wf.getInt(sizeObj), hf.getInt(sizeObj) };
        } catch (Throwable ignored) {
            return null;
        }
    }

    public static int[] parseFlattenSize(String flatten, String key) {
        if (flatten == null || key == null) {
            return null;
        }
        String prefix = key + "=";
        String[] parts = flatten.split(";");
        for (int i = 0; i < parts.length; i++) {
            String part = parts[i].trim();
            if (!part.startsWith(prefix)) {
                continue;
            }
            String val = part.substring(prefix.length()).trim();
            int sep = val.indexOf('x');
            if (sep <= 0) {
                sep = val.indexOf(',');
            }
            if (sep <= 0 || sep >= val.length() - 1) {
                return null;
            }
            try {
                int w = Integer.parseInt(val.substring(0, sep).trim());
                int h = Integer.parseInt(val.substring(sep + 1).trim());
                return new int[] { w, h };
            } catch (Throwable ignored) {
                return null;
            }
        }
        return null;
    }

    private static String safeRearCameraCount() {
        try {
            return String.valueOf(RearCamera.getNumberOfCameras());
        } catch (Throwable directErr) {
            try {
                Method m = RearCamera.class.getDeclaredMethod("getNumberOfCameras");
                m.setAccessible(true);
                return String.valueOf(m.invoke(null));
            } catch (Throwable ignored) {
                return "unsupported(" + directErr.getClass().getSimpleName() + ")";
            }
        }
    }

    public static String collect(Context ctx, RearCamera cam) {
        StringBuilder sb = new StringBuilder();
        sb.append("=== Device & Firmware ===\n");
        sb.append("model=").append(Build.MODEL)
                .append(" sdk=").append(Build.VERSION.SDK_INT)
                .append(" board=").append(Build.BOARD)
                .append(" hardware=").append(Build.HARDWARE).append('\n');
        sb.append("ro.build.product=").append(getProp("ro.build.product")).append('\n');
        sb.append("ro.board.platform=").append(getProp("ro.board.platform")).append('\n');
        sb.append("ro.hardware.gyromountangle=").append(getProp("ro.hardware.gyromountangle")).append('\n');
        sb.append("ro.hardware.accelmountangle=").append(getProp("ro.hardware.accelmountangle")).append('\n');
        sb.append("ro.hardware.leverarm=").append(getProp("ro.hardware.leverarm")).append('\n');

        sb.append("\n=== Android SensorManager ===\n");
        try {
            if (ctx != null) {
                SensorManager sm = (SensorManager) ctx.getSystemService(Context.SENSOR_SERVICE);
                if (sm != null) {
                    List<Sensor> sensors = sm.getSensorList(Sensor.TYPE_ALL);
                    sb.append("sensor_count=").append(sensors == null ? 0 : sensors.size()).append('\n');
                    if (sensors != null) {
                        for (int i = 0; i < sensors.size(); i++) {
                            Sensor s = sensors.get(i);
                            sb.append("  [").append(i).append("] type=").append(s.getType())
                                    .append(" name=").append(s.getName())
                                    .append(" vendor=").append(s.getVendor())
                                    .append(" minDelay=").append(s.getMinDelay()).append('\n');
                        }
                    }
                } else {
                    sb.append("SensorManager=null\n");
                }
            } else {
                sb.append("Context=null\n");
            }
        } catch (Throwable t) {
            sb.append("SensorManager error: ").append(t).append('\n');
        }

        sb.append("\n=== IPgsService (com.hkmc.micom.pgs) ===\n");
        try {
            Class<?> smCls = Class.forName("android.os.ServiceManager");
            Method getSvc = smCls.getMethod("getService", String.class);
            IBinder binder = (IBinder) getSvc.invoke(null, "com.hkmc.micom.pgs");
            if (binder == null) {
                sb.append("binder=null\n");
            } else {
                ClassLoader cl = ctx != null ? ctx.getClassLoader() : SystemInspector.class.getClassLoader();
                Class<?> stubCls = Class.forName("com.hkmc.pgs.IPgsService$Stub", false, cl);
                Method asIf = stubCls.getMethod("asInterface", IBinder.class);
                Object pgs = asIf.invoke(null, binder);
                sb.append("pgs_proxy=").append(pgs == null ? "null" : pgs.getClass().getName()).append('\n');
                if (pgs != null) {
                    sb.append("isHandoverCompleted=").append(safeInvoke(pgs, "isHandoverCompleted")).append('\n');
                    sb.append("getHandoverStatus=").append(safeInvoke(pgs, "getHandoverStatus")).append('\n');
                    sb.append("getRvmGuideLineState=").append(safeInvoke(pgs, "getRvmGuideLineState")).append('\n');
                    sb.append("isSupportDynamicGuideLine=").append(safeInvoke(pgs, "isSupportDynamicGuideLine")).append('\n');
                    sb.append("isSupportRvmRearView=").append(safeInvoke(pgs, "isSupportRvmRearView")).append('\n');
                }
            }
        } catch (Throwable t) {
            sb.append("IPgsService error: ").append(t).append('\n');
        }

        sb.append("\n=== Standard Camera Static ===\n");
        try {
            sb.append("Camera.getNumberOfCameras=").append(Camera.getNumberOfCameras()).append('\n');
        } catch (Throwable t) {
            sb.append("Camera.getNumberOfCameras err=").append(t).append('\n');
        }

        sb.append("\n=== RearCamera Static & Parameters ===\n");
        sb.append("getNumberOfCameras=").append(safeRearCameraCount()).append('\n');
        try {
            sb.append("getCameraType=").append(RearCamera.getCameraType()).append('\n');
        } catch (Throwable t) {
            sb.append("getCameraType err=").append(t).append('\n');
        }
        try {
            sb.append("getGearStatus=").append(RearCamera.getGearStatus()).append('\n');
        } catch (Throwable t) {
            sb.append("getGearStatus err=").append(t).append('\n');
        }
        if (cam != null) {
            sb.append(collectRearCameraParams(cam));
        }
        return sb.toString();
    }

    public static String collectRearCameraParams(RearCamera cam) {
        if (cam == null) return "RearCamera=null\n";
        StringBuilder sb = new StringBuilder();
        try {
            final RearCamera.Parameters p = cam.getParameters();
            if (p == null) {
                return "getParameters=null\n";
            }
            sb.append("flatten=").append(safeStr(new Getter() {
                @Override public String get() { return p.flatten(); }
            })).append('\n');
            sb.append("previewSize=").append(safeStr(new Getter() {
                @Override public String get() {
                    int[] sz = null;
                    try { sz = readSizeFields(p.getPreviewSize()); } catch (Throwable ignored) {}
                    if (sz == null) {
                        try { sz = parseFlattenSize(p.flatten(), "preview-size"); } catch (Throwable ignored) {}
                    }
                    return sz == null ? "null" : (sz[0] + "x" + sz[1]);
                }
            })).append('\n');
            sb.append("previewFormat=").append(safeStr(new Getter() {
                @Override public String get() { return String.valueOf(p.getPreviewFormat()); }
            })).append('\n');
            sb.append("previewFrameRate=").append(safeStr(new Getter() {
                @Override public String get() { return String.valueOf(p.getPreviewFrameRate()); }
            })).append('\n');
            sb.append("previewFpsRange=").append(safeStr(new Getter() {
                @Override public String get() {
                    int[] r = new int[2];
                    p.getPreviewFpsRange(r);
                    return "[" + r[0] + "," + r[1] + "]";
                }
            })).append('\n');
            sb.append("overlay=").append(safeStr(new Getter() {
                @Override public String get() {
                    int[] ov = null;
                    try { ov = readSizeFields(p.getPreviewOverlay()); } catch (Throwable ignored) {}
                    if (ov == null) {
                        try { ov = parseFlattenSize(p.flatten(), "preview-overlay"); } catch (Throwable ignored) {}
                    }
                    return ov == null ? "null" : (ov[0] + "x" + ov[1]);
                }
            })).append('\n');
            sb.append("hFov=").append(safeStr(new Getter() {
                @Override public String get() { return String.format(Locale.US, "%.2f", p.getHorizontalViewAngle()); }
            })).append(" vFov=").append(safeStr(new Getter() {
                @Override public String get() { return String.format(Locale.US, "%.2f", p.getVerticalViewAngle()); }
            })).append(" focalLen=").append(safeStr(new Getter() {
                @Override public String get() { return String.format(Locale.US, "%.3f", p.getFocalLength()); }
            })).append('\n');
        } catch (Throwable t) {
            sb.append("getParameters err=").append(t).append('\n');
        }
        return sb.toString();
    }

    public static String collectStdCamera(Camera cam, int cameraId) {
        if (cam == null) return "StdCamera=null\n";
        StringBuilder sb = new StringBuilder();
        sb.append("\n=== Standard Camera(").append(cameraId).append(") Parameters ===\n");
        try {
            final Camera.Parameters p = cam.getParameters();
            if (p == null) {
                sb.append("getParameters=null\n");
                return sb.toString();
            }
            sb.append("flatten=").append(safeStr(new Getter() {
                @Override public String get() { return p.flatten(); }
            })).append('\n');
            sb.append("previewSize=").append(safeStr(new Getter() {
                @Override public String get() {
                    Camera.Size sz = p.getPreviewSize();
                    return sz == null ? "null" : (sz.width + "x" + sz.height);
                }
            })).append('\n');
            sb.append("previewFormat=").append(safeStr(new Getter() {
                @Override public String get() { return String.valueOf(p.getPreviewFormat()); }
            })).append('\n');
            sb.append("supportedSizes=").append(safeStr(new Getter() {
                @Override public String get() {
                    List<Camera.Size> list = p.getSupportedPreviewSizes();
                    if (list == null) return "null";
                    StringBuilder ls = new StringBuilder();
                    for (int i = 0; i < list.size(); i++) {
                        if (i > 0) ls.append(',');
                        Camera.Size s = list.get(i);
                        ls.append(s.width).append('x').append(s.height);
                    }
                    return ls.toString();
                }
            })).append('\n');
            sb.append("supportedFormats=").append(safeStr(new Getter() {
                @Override public String get() {
                    List<Integer> list = p.getSupportedPreviewFormats();
                    return list == null ? "null" : list.toString();
                }
            })).append('\n');
        } catch (Throwable t) {
            sb.append("StdCamera getParameters err=").append(t).append('\n');
        }
        return sb.toString();
    }

    public static String dumpCameraLogcat(File outFile, String label) {
        if (outFile == null) return "err:null_file";
        Process proc = null;
        try {
            proc = Runtime.getRuntime().exec(new String[]{
                    "logcat", "-d", "-v", "time",
                    "TCC_CAMERA_HAL:V", "TCC_V4l2_Camera:V", "TCC_CAMERA_MODULE:V",
                    "TCC_RearCamera_HAL:V", "TCC_RearCamera_V4L2:V", "TCC_RearCamera_HAL_Module:V",
                    "CameraService:V", "CameraClient:V", "RearCameraService:V",
                    "RearCameraClient:V", "RearCamera-JNI:V",
                    "gralloc:V", "[Gralloc-ERROR]:V", "[Gralloc-Warning]:V",
                    "BufferQueue:W", "GLSurfaceView:W", "Mali:W", "libEGL:W", "*:S"
            });
            final InputStream is = proc.getInputStream();
            final ByteArrayOutputStream baos = new ByteArrayOutputStream(16384);
            final int maxBytes = 256 * 1024;
            final boolean[] truncated = new boolean[]{false};
            Thread reader = new Thread(new Runnable() {
                @Override
                public void run() {
                    byte[] buf = new byte[4096];
                    int total = 0;
                    try {
                        int n;
                        while ((n = is.read(buf)) >= 0) {
                            if (n == 0) continue;
                            int keep = Math.min(n, maxBytes - total);
                            if (keep > 0) {
                                baos.write(buf, 0, keep);
                                total += keep;
                            }
                            if (total >= maxBytes) {
                                truncated[0] = true;
                                break;
                            }
                        }
                    } catch (Throwable ignored) {
                    }
                }
            }, "vav-logcat-read");
            reader.setDaemon(true);
            reader.start();
            reader.join(2000L);
            boolean timedOut = reader.isAlive();
            if (proc != null) {
                try { proc.destroy(); } catch (Throwable ignored) {}
            }
            if (timedOut) {
                try { reader.join(200L); } catch (Throwable ignored) {}
            }

            byte[] data = baos.toByteArray();
            String hdr = "\n=== logcat snapshot (" + (label == null ? "" : label) + ")"
                    + (timedOut ? " [timeout]" : "")
                    + (truncated[0] ? " [truncated]" : "")
                    + " ===\n";
            FileOutputStream fos = new FileOutputStream(outFile, true);
            try {
                fos.write(hdr.getBytes("UTF-8"));
                if (data.length > 0) {
                    fos.write(data);
                    if (data[data.length - 1] != '\n') {
                        fos.write('\n');
                    }
                } else {
                    fos.write("(empty)\n".getBytes("UTF-8"));
                }
            } finally {
                fos.close();
            }
            outFile.setReadable(true, false);
            return "ok bytes=" + data.length + (timedOut ? " timeout" : "");
        } catch (Throwable t) {
            if (proc != null) {
                try { proc.destroy(); } catch (Throwable ignored) {}
            }
            return "err:" + t.getClass().getSimpleName() + "(" + t.getMessage() + ")";
        }
    }

    public static String captureSurfaceFlinger(File outFile) {
        if (outFile == null) return "err:null_file";
        Process proc = null;
        try {
            proc = Runtime.getRuntime().exec(new String[]{"dumpsys", "SurfaceFlinger"});
            final InputStream is = proc.getInputStream();
            final ByteArrayOutputStream baos = new ByteArrayOutputStream(16384);
            final int maxBytes = 256 * 1024;
            Thread reader = new Thread(new Runnable() {
                @Override
                public void run() {
                    byte[] buf = new byte[4096];
                    int total = 0;
                    try {
                        int n;
                        while ((n = is.read(buf)) >= 0) {
                            if (n == 0) continue;
                            int keep = Math.min(n, maxBytes - total);
                            if (keep > 0) {
                                baos.write(buf, 0, keep);
                                total += keep;
                            }
                            if (total >= maxBytes) {
                                break;
                            }
                        }
                    } catch (Throwable ignored) {
                    }
                }
            }, "vav-sf-read");
            reader.setDaemon(true);
            reader.start();
            reader.join(2000L);
            if (proc != null) {
                try { proc.destroy(); } catch (Throwable ignored) {}
            }
            if (reader.isAlive()) {
                try { reader.join(200L); } catch (Throwable ignored) {}
            }
            byte[] data = baos.toByteArray();
            if (data.length == 0) {
                return "empty";
            }
            FileOutputStream fos = new FileOutputStream(outFile, false);
            try {
                fos.write(data);
            } finally {
                fos.close();
            }
            outFile.setReadable(true, false);
            return "ok:" + data.length;
        } catch (Throwable t) {
            if (proc != null) {
                try { proc.destroy(); } catch (Throwable ignored) {}
            }
            return "err:" + t.getClass().getSimpleName();
        }
    }

    private interface Getter {
        String get();
    }

    private static String safeStr(Getter g) {
        try {
            return g.get();
        } catch (Throwable t) {
            return "err:" + t.getClass().getSimpleName() + "(" + t.getMessage() + ")";
        }
    }

    private static String safeInvoke(Object target, String method) {
        try {
            Method m = target.getClass().getMethod(method);
            return String.valueOf(m.invoke(target));
        } catch (Throwable t) {
            return "err:" + t.getClass().getSimpleName();
        }
    }

    public static String getProp(String key) {
        try {
            Class<?> sp = Class.forName("android.os.SystemProperties");
            Method get = sp.getMethod("get", String.class, String.class);
            return String.valueOf(get.invoke(null, key, ""));
        } catch (Throwable t) {
            return "";
        }
    }

    public static boolean isPgsServiceRegistered() {
        try {
            Class<?> smCls = Class.forName("android.os.ServiceManager");
            Method getSvc = smCls.getMethod("getService", String.class);
            return getSvc.invoke(null, "com.hkmc.micom.pgs") != null;
        } catch (Throwable ignored) {
            return false;
        }
    }

    /**
     * Queries HKMC IPgsService for Cortex-M4 earlycamera handover completion.
     * Returns FALSE if PGS binder isn't ready yet or explicitly reports incomplete,
     * TRUE once handover is complete, or null if IPgsService lacks handover getters.
     */
    public static Boolean queryHandoverCompleted(Context ctx) {
        try {
            Class<?> smCls = Class.forName("android.os.ServiceManager");
            Method getSvc = smCls.getMethod("getService", String.class);
            IBinder binder = (IBinder) getSvc.invoke(null, "com.hkmc.micom.pgs");
            if (binder == null) {
                return Boolean.FALSE;
            }
            ClassLoader cl = ctx != null ? ctx.getClassLoader() : SystemInspector.class.getClassLoader();
            Class<?> stubCls = Class.forName("com.hkmc.pgs.IPgsService$Stub", false, cl);
            Method asIf = stubCls.getMethod("asInterface", IBinder.class);
            Object pgs = asIf.invoke(null, binder);
            if (pgs == null) {
                return Boolean.FALSE;
            }
            Class<?> pgsCls = pgs.getClass();
            String[] names = new String[] { "isHandoverCompleted", "getHandoverStatus" };
            for (int i = 0; i < names.length; i++) {
                try {
                    Method m = pgsCls.getMethod(names[i]);
                    Object res = m.invoke(pgs);
                    if (res instanceof Boolean) {
                        return (Boolean) res;
                    }
                } catch (NoSuchMethodException ignored) {
                }
            }
            return null;
        } catch (Throwable ignored) {
            return Boolean.FALSE;
        }
    }
}
