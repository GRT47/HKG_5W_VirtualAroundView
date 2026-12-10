package dev.hkgvav.probe;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Pure-Java loader & serializer for USB/device buildless camera calibration overrides
 * (`cal_override.json` synced to `/data/hmgapi/public/vav_probe/cal_override.json`).
 * Zero android.* or org.json.* dependencies so HostTests validates parsing and clamping on host JVM.
 */
public final class CalibrationOverride {
    public static final String OVERRIDE_FILE_PATH = "/data/hmgapi/public/vav_probe/cal_override.json";
    private static final int MAX_FILE_BYTES = 64 * 1024;

    private static String cachedPath;
    private static long cachedMtime = Long.MIN_VALUE;
    private static long cachedLen = -1L;
    private static String cachedBaseId;
    private static VehicleProfile cachedResult;

    private CalibrationOverride() {
    }

    public static synchronized void clearCache() {
        cachedPath = null;
        cachedMtime = Long.MIN_VALUE;
        cachedLen = -1L;
        cachedBaseId = null;
        cachedResult = null;
    }

    public static VehicleProfile loadCached(VehicleProfile base) {
        return loadFromFile(base, new File(OVERRIDE_FILE_PATH));
    }

    public static synchronized VehicleProfile loadFromFile(VehicleProfile base, File file) {
        VehicleProfile b = (base != null) ? base : VehicleProfile.NIRO_EV;
        if (file == null || !file.isFile()) {
            cachedPath = null;
            cachedMtime = Long.MIN_VALUE;
            cachedLen = -1L;
            cachedBaseId = b.id;
            cachedResult = b;
            return b;
        }
        String path = file.getAbsolutePath();
        long mtime = file.lastModified();
        long len = file.length();
        if (len <= 0L || len > MAX_FILE_BYTES) {
            return b;
        }
        if (cachedResult != null
                && path.equals(cachedPath)
                && mtime == cachedMtime
                && len == cachedLen
                && b.id.equals(cachedBaseId)) {
            return cachedResult;
        }
        String jsonText = readUtf8(file, (int) len);
        VehicleProfile applied = parseAndApply(b, jsonText);
        cachedPath = path;
        cachedMtime = mtime;
        cachedLen = len;
        cachedBaseId = b.id;
        cachedResult = applied;
        return applied;
    }

    public static VehicleProfile parseAndApply(VehicleProfile base, String jsonText) {
        VehicleProfile b = (base != null) ? base : VehicleProfile.NIRO_EV;
        if (jsonText == null) {
            return b;
        }
        Map<String, Object> kv = parseFlatJsonObject(jsonText);
        if (kv == null || kv.isEmpty()) {
            return b;
        }
        Object enObj = kv.get("enabled");
        if (enObj instanceof Boolean && !((Boolean) enObj).booleanValue()) {
            return b;
        }
        Object pidObj = kv.get("profile_id");
        if (pidObj instanceof String) {
            String pid = ((String) pidObj).trim();
            if (pid.length() > 0 && !"*".equals(pid) && !"any".equalsIgnoreCase(pid)
                    && !pid.equalsIgnoreCase(b.id)) {
                return b;
            }
        }

        int[] applied = new int[1];
        float fx = pickFloat(kv, "fx", b.fx, 120.0f, 2000.0f, applied);
        float fy = pickFloat(kv, "fy", b.fy, 120.0f, 2000.0f, applied);
        float k1 = pickFloat(kv, "k1", b.k1, -1.0f, 1.0f, applied);
        float k2 = pickFloat(kv, "k2", b.k2, -1.0f, 1.0f, applied);
        float cx = pickFloat(kv, "cx", b.cx, 100.0f, 1180.0f, applied);
        float cy = pickFloat(kv, "cy", b.cy, 80.0f, 640.0f, applied);
        float pitchDeg = pickFloat(kv, "pitch_deg", b.pitchDeg, 2.0f, 75.0f, applied);
        float rollDeg = pickFloat(kv, "roll_deg", b.rollDeg, -20.0f, 20.0f, applied);
        float yawDeg = pickFloat(kv, "yaw_deg", b.yawDeg, -25.0f, 25.0f, applied);
        float camZ = pickFloat(kv, "cam_z", b.camZ, 0.25f, 2.50f, applied);
        float camX = pickFloat(kv, "cam_x", b.camX, -2.50f, -0.10f, applied);
        float minVPx = pickFloat(kv, "min_v_px", b.minVPx, 40.0f, 560.0f, applied);
        float bumperVEdge = pickFloat(kv, "bumper_v_edge", b.bumperVEdge, 380.0f, 720.0f, applied);
        float bumperVArch = pickFloat(kv, "bumper_v_arch", b.bumperVArch, -80.0f, 120.0f, applied);

        double wheelbaseM = pickDouble(kv, "wheelbase_m", b.wheelbaseM, 1.80, 4.50, applied);
        double trackM = pickDouble(kv, "track_m", b.trackM, 1.10, 2.30, applied);
        double rearTrackM = pickDouble(kv, "rear_track_m", b.rearTrackM, 1.10, 2.30, applied);
        double effRearTrackM = pickDouble(kv, "effective_rear_track_m", b.effectiveRearTrackM, 1.10, 2.30, applied);
        double rearOverhangM = pickDouble(kv, "rear_overhang_m", b.rearOverhangM, 0.30, 1.80, applied);
        double frontOverhangM = pickDouble(kv, "front_overhang_m", b.frontOverhangM, 0.30, 1.80, applied);
        double widthMirrorsM = pickDouble(kv, "width_mirrors_m", b.widthMirrorsM, 1.40, 2.60, applied);
        double defaultSteerRatio = pickDouble(kv, "default_steer_ratio", b.defaultSteerRatio, 9.0, 20.0, applied);

        if (applied[0] == 0) {
            return b;
        }
        return b.withCalibration(
                fx, fy, k1, k2, cx, cy,
                pitchDeg, rollDeg, yawDeg, camZ, camX,
                minVPx, bumperVEdge, bumperVArch,
                wheelbaseM, trackM, rearTrackM, effRearTrackM,
                rearOverhangM, frontOverhangM, widthMirrorsM, defaultSteerRatio);
    }

    public static String toJson(VehicleProfile vp) {
        VehicleProfile p = (vp != null) ? vp : VehicleProfile.NIRO_EV;
        StringBuilder sb = new StringBuilder(640);
        sb.append("{\n");
        sb.append("  \"enabled\": true,\n");
        sb.append("  \"profile_id\": \"").append(p.id).append("\",\n");
        sb.append(String.format(Locale.US, "  \"fx\": %.4f,\n", p.fx));
        sb.append(String.format(Locale.US, "  \"fy\": %.4f,\n", p.fy));
        sb.append(String.format(Locale.US, "  \"k1\": %.4f,\n", p.k1));
        sb.append(String.format(Locale.US, "  \"k2\": %.4f,\n", p.k2));
        sb.append(String.format(Locale.US, "  \"cx\": %.4f,\n", p.cx));
        sb.append(String.format(Locale.US, "  \"cy\": %.4f,\n", p.cy));
        sb.append(String.format(Locale.US, "  \"pitch_deg\": %.4f,\n", p.pitchDeg));
        sb.append(String.format(Locale.US, "  \"roll_deg\": %.4f,\n", p.rollDeg));
        sb.append(String.format(Locale.US, "  \"yaw_deg\": %.4f,\n", p.yawDeg));
        sb.append(String.format(Locale.US, "  \"cam_z\": %.4f,\n", p.camZ));
        sb.append(String.format(Locale.US, "  \"cam_x\": %.4f,\n", p.camX));
        sb.append(String.format(Locale.US, "  \"min_v_px\": %.2f,\n", p.minVPx));
        sb.append(String.format(Locale.US, "  \"bumper_v_edge\": %.2f,\n", p.bumperVEdge));
        sb.append(String.format(Locale.US, "  \"bumper_v_arch\": %.2f,\n", p.bumperVArch));
        sb.append(String.format(Locale.US, "  \"wheelbase_m\": %.4f,\n", p.wheelbaseM));
        sb.append(String.format(Locale.US, "  \"track_m\": %.4f,\n", p.trackM));
        sb.append(String.format(Locale.US, "  \"rear_track_m\": %.4f,\n", p.rearTrackM));
        sb.append(String.format(Locale.US, "  \"effective_rear_track_m\": %.4f,\n", p.effectiveRearTrackM));
        sb.append(String.format(Locale.US, "  \"rear_overhang_m\": %.4f,\n", p.rearOverhangM));
        sb.append(String.format(Locale.US, "  \"front_overhang_m\": %.4f,\n", p.frontOverhangM));
        sb.append(String.format(Locale.US, "  \"width_mirrors_m\": %.4f,\n", p.widthMirrorsM));
        sb.append(String.format(Locale.US, "  \"default_steer_ratio\": %.4f\n", p.defaultSteerRatio));
        sb.append("}\n");
        return sb.toString();
    }

    private static float pickFloat(Map<String, Object> kv, String key, float defVal,
                                   float lo, float hi, int[] appliedCount) {
        Object o = kv.get(key);
        if (!(o instanceof Number)) {
            return defVal;
        }
        double d = ((Number) o).doubleValue();
        if (Double.isNaN(d) || Double.isInfinite(d)) {
            return defVal;
        }
        appliedCount[0]++;
        return (float) Math.max(lo, Math.min(hi, d));
    }

    private static double pickDouble(Map<String, Object> kv, String key, double defVal,
                                     double lo, double hi, int[] appliedCount) {
        Object o = kv.get(key);
        if (!(o instanceof Number)) {
            return defVal;
        }
        double d = ((Number) o).doubleValue();
        if (Double.isNaN(d) || Double.isInfinite(d)) {
            return defVal;
        }
        appliedCount[0]++;
        return Math.max(lo, Math.min(hi, d));
    }

    private static String readUtf8(File file, int expectedLen) {
        FileInputStream fis = null;
        try {
            fis = new FileInputStream(file);
            ByteArrayOutputStream baos = new ByteArrayOutputStream(Math.max(256, expectedLen));
            byte[] buf = new byte[4096];
            int n;
            while ((n = fis.read(buf)) > 0) {
                baos.write(buf, 0, n);
                if (baos.size() > MAX_FILE_BYTES) {
                    return null;
                }
            }
            return new String(baos.toByteArray(), "UTF-8");
        } catch (Throwable ignored) {
            return null;
        } finally {
            if (fis != null) {
                try { fis.close(); } catch (Throwable ignored) {}
            }
        }
    }

    private static Map<String, Object> parseFlatJsonObject(String s) {
        int n = s.length();
        int[] p = new int[] { 0 };
        skipWs(s, p, n);
        if (p[0] >= n || s.charAt(p[0]) != '{') {
            return null;
        }
        p[0]++;
        Map<String, Object> map = new HashMap<String, Object>();
        while (p[0] < n) {
            skipWs(s, p, n);
            if (p[0] >= n) return null;
            char c = s.charAt(p[0]);
            if (c == '}') {
                p[0]++;
                return map;
            }
            if (c == ',') {
                p[0]++;
                continue;
            }
            if (c != '"') {
                return null;
            }
            String key = readJsonString(s, p, n);
            if (key == null) return null;
            skipWs(s, p, n);
            if (p[0] >= n || s.charAt(p[0]) != ':') return null;
            p[0]++;
            skipWs(s, p, n);
            if (p[0] >= n) return null;
            char vc = s.charAt(p[0]);
            if (vc == '"') {
                String sv = readJsonString(s, p, n);
                if (sv == null) return null;
                map.put(key, sv);
            } else if (vc == '{' || vc == '[') {
                if (!skipComposite(s, p, n)) return null;
            } else {
                int start = p[0];
                while (p[0] < n) {
                    char tc = s.charAt(p[0]);
                    if (tc == ',' || tc == '}' || tc <= ' ') break;
                    p[0]++;
                }
                String tok = s.substring(start, p[0]);
                if (tok.length() == 0) return null;
                if ("true".equals(tok)) {
                    map.put(key, Boolean.TRUE);
                } else if ("false".equals(tok)) {
                    map.put(key, Boolean.FALSE);
                } else if ("null".equals(tok)) {
                    map.put(key, null);
                } else {
                    try {
                        map.put(key, Double.valueOf(Double.parseDouble(tok)));
                    } catch (NumberFormatException ignored) {
                        return null;
                    }
                }
            }
        }
        return null;
    }

    private static void skipWs(String s, int[] p, int n) {
        while (p[0] < n) {
            char c = s.charAt(p[0]);
            if (c != ' ' && c != '\t' && c != '\r' && c != '\n' && c != '\uFEFF') break;
            p[0]++;
        }
    }

    private static String readJsonString(String s, int[] p, int n) {
        if (p[0] >= n || s.charAt(p[0]) != '"') return null;
        p[0]++;
        StringBuilder sb = new StringBuilder();
        while (p[0] < n) {
            char c = s.charAt(p[0]++);
            if (c == '"') {
                return sb.toString();
            }
            if (c == '\\') {
                if (p[0] >= n) return null;
                char e = s.charAt(p[0]++);
                switch (e) {
                    case '"': case '\\': case '/': sb.append(e); break;
                    case 'b': sb.append('\b'); break;
                    case 'f': sb.append('\f'); break;
                    case 'n': sb.append('\n'); break;
                    case 'r': sb.append('\r'); break;
                    case 't': sb.append('\t'); break;
                    case 'u':
                        if (p[0] + 4 > n) return null;
                        try {
                            sb.append((char) Integer.parseInt(s.substring(p[0], p[0] + 4), 16));
                            p[0] += 4;
                        } catch (NumberFormatException ex) {
                            return null;
                        }
                        break;
                    default: return null;
                }
            } else {
                sb.append(c);
            }
        }
        return null;
    }

    private static boolean skipComposite(String s, int[] p, int n) {
        int depth = 0;
        boolean inStr = false;
        while (p[0] < n) {
            char c = s.charAt(p[0]++);
            if (inStr) {
                if (c == '\\') {
                    if (p[0] >= n) return false;
                    p[0]++;
                } else if (c == '"') {
                    inStr = false;
                }
            } else {
                if (c == '"') {
                    inStr = true;
                } else if (c == '{' || c == '[') {
                    depth++;
                } else if (c == '}' || c == ']') {
                    depth--;
                    if (depth == 0) return true;
                }
            }
        }
        return false;
    }
}
