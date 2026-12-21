package dev.hkgvav.probe;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Pure-Java persistence helper for auto-detected or user-learned HSCAN mux profiles
 * (`auto_can_profile.json`) and live learning status (`can_learn_status.txt`).
 * Zero android.* or org.json.* dependencies so HostTests validates round-trips on host JVM.
 */
public final class CanProfileStore {
    public static final String PROFILE_FILE_PATH = ProbeSession.ROOT_DIR + "/auto_can_profile.json";
    public static final String LEARN_STATUS_PATH = ProbeSession.ROOT_DIR + "/can_learn_status.txt";
    private static final int MAX_FILE_BYTES = 16 * 1024;

    public static final class StoredCanProfile {
        public final String source;
        public final String profileId;
        public final int fnWhl;
        public final int fnSas;
        public final int fnGear;
        public final int gearMinLen;
        public final int gearByteIndex;
        public final int gearBitShift;
        public final int gearValP;
        public final int gearValR;
        public final int gearValN;
        public final int gearValD;
        public final int sasSign;
        public final long learnedAtMs;

        public StoredCanProfile(
                String source,
                String profileId,
                int fnWhl,
                int fnSas,
                int fnGear,
                int gearMinLen,
                int gearByteIndex,
                int gearBitShift,
                int gearValP,
                int gearValR,
                int gearValN,
                int gearValD,
                int sasSign,
                long learnedAtMs) {
            this.source = (source == null || source.length() == 0) ? "auto" : source;
            this.profileId = (profileId == null || profileId.length() == 0) ? "de22ev" : profileId;
            this.fnWhl = fnWhl & 0xFF;
            this.fnSas = fnSas & 0xFF;
            this.fnGear = fnGear & 0xFF;
            this.gearMinLen = Math.max(1, gearMinLen);
            this.gearByteIndex = Math.max(0, gearByteIndex);
            this.gearBitShift = Math.max(0, Math.min(4, gearBitShift));
            this.gearValP = gearValP & 0x0F;
            this.gearValR = gearValR & 0x0F;
            this.gearValN = gearValN & 0x0F;
            this.gearValD = gearValD & 0x0F;
            this.sasSign = (sasSign < 0) ? -1 : 1;
            this.learnedAtMs = learnedAtMs;
        }

        public static StoredCanProfile fromProfile(VehicleProfile vp, String source, long timestampMs) {
            VehicleProfile p = (vp != null) ? vp : VehicleProfile.NIRO_EV;
            return new StoredCanProfile(
                    source,
                    p.id,
                    p.fnWhlSpd11,
                    p.fnSas11,
                    p.fnGear,
                    p.gearMinLen,
                    p.gearByteIndex,
                    p.gearBitShift,
                    p.gearValP,
                    p.gearValR,
                    p.gearValN,
                    p.gearValD,
                    p.sasSign,
                    timestampMs);
        }

        public VehicleProfile resolve(VehicleProfile geomBase) {
            if (!"learned".equalsIgnoreCase(source) && !"learned".equalsIgnoreCase(profileId)) {
                VehicleProfile builtin = VehicleProfile.findById(profileId);
                if (geomBase == VehicleProfile.CN7 && builtin == VehicleProfile.IKPE2) return geomBase;
                if (builtin == VehicleProfile.CN7 && geomBase != null && geomBase != VehicleProfile.CN7) {
                    return geomBase;
                }
                if (builtin != null) {
                    return builtin;
                }
            }
            VehicleProfile base = (geomBase != null) ? geomBase : VehicleProfile.NIRO_EV;
            VehicleProfile learned = base.withCanMap(
                    "learned",
                    String.format(Locale.US, "Learned CAN (WHL 0x%02X / SAS 0x%02X / GEAR 0x%02X)",
                            fnWhl, fnSas, fnGear),
                    fnWhl,
                    fnSas,
                    fnGear,
                    gearMinLen,
                    gearByteIndex,
                    gearBitShift,
                    gearValP,
                    gearValR,
                    gearValN,
                    gearValD,
                    sasSign,
                    true);
            // Old learned profiles could pick a speed-dependent nibble of 0x5E.
            if (base == VehicleProfile.CN7 && !base.matchesCanMap(learned)) return base;
            return learned;
        }
    }

    private CanProfileStore() {
    }

    public static String toJson(StoredCanProfile sp) {
        if (sp == null) {
            return "";
        }
        StringBuilder sb = new StringBuilder(320);
        sb.append("{\n");
        sb.append("  \"v\": 1,\n");
        sb.append("  \"source\": \"").append(escapeJson(sp.source)).append("\",\n");
        sb.append("  \"profile_id\": \"").append(escapeJson(sp.profileId)).append("\",\n");
        sb.append(String.format(Locale.US, "  \"fn_whl\": %d,\n", sp.fnWhl));
        sb.append(String.format(Locale.US, "  \"fn_sas\": %d,\n", sp.fnSas));
        sb.append(String.format(Locale.US, "  \"fn_gear\": %d,\n", sp.fnGear));
        sb.append(String.format(Locale.US, "  \"gear_min_len\": %d,\n", sp.gearMinLen));
        sb.append(String.format(Locale.US, "  \"gear_byte_index\": %d,\n", sp.gearByteIndex));
        sb.append(String.format(Locale.US, "  \"gear_bit_shift\": %d,\n", sp.gearBitShift));
        sb.append(String.format(Locale.US, "  \"gear_val_p\": %d,\n", sp.gearValP));
        sb.append(String.format(Locale.US, "  \"gear_val_r\": %d,\n", sp.gearValR));
        sb.append(String.format(Locale.US, "  \"gear_val_n\": %d,\n", sp.gearValN));
        sb.append(String.format(Locale.US, "  \"gear_val_d\": %d,\n", sp.gearValD));
        sb.append(String.format(Locale.US, "  \"sas_sign\": %d,\n", sp.sasSign));
        sb.append(String.format(Locale.US, "  \"learned_at_ms\": %d\n", sp.learnedAtMs));
        sb.append("}\n");
        return sb.toString();
    }

    public static StoredCanProfile parseJson(String text) {
        if (text == null || text.trim().length() == 0) {
            return null;
        }
        Map<String, String> kv = parseSimpleJson(text);
        if (kv == null || kv.isEmpty()) {
            return null;
        }
        String src = kv.get("source");
        String pid = kv.get("profile_id");
        if (pid == null || pid.length() == 0) {
            return null;
        }
        if ("learned".equalsIgnoreCase(src) || "learned".equalsIgnoreCase(pid)) {
            Integer fnWhl = parseOptInt(kv.get("fn_whl"));
            Integer fnSas = parseOptInt(kv.get("fn_sas"));
            Integer fnGear = parseOptInt(kv.get("fn_gear"));
            Integer gByte = parseOptInt(kv.get("gear_byte_index"));
            Integer gShift = parseOptInt(kv.get("gear_bit_shift"));
            Integer gP = parseOptInt(kv.get("gear_val_p"));
            Integer gR = parseOptInt(kv.get("gear_val_r"));
            Integer gN = parseOptInt(kv.get("gear_val_n"));
            Integer gD = parseOptInt(kv.get("gear_val_d"));
            if (fnWhl == null || fnSas == null || fnGear == null
                    || gByte == null || gShift == null
                    || gP == null || gR == null || gN == null || gD == null) {
                return null;
            }
            int gMin = Math.max(gByte.intValue() + 1, parseInt(kv.get("gear_min_len"), gByte.intValue() + 1));
            int sSign = parseInt(kv.get("sas_sign"), 1) < 0 ? -1 : 1;
            long ts = parseLong(kv.get("learned_at_ms"), 0L);
            return new StoredCanProfile("learned", "learned",
                    fnWhl.intValue(), fnSas.intValue(), fnGear.intValue(),
                    gMin, gByte.intValue(), gShift.intValue(),
                    gP.intValue(), gR.intValue(), gN.intValue(), gD.intValue(),
                    sSign, ts);
        }
        VehicleProfile builtin = VehicleProfile.findById(pid);
        if (builtin == null) {
            return null;
        }
        long ts = parseLong(kv.get("learned_at_ms"), 0L);
        return StoredCanProfile.fromProfile(builtin, (src != null && src.length() > 0) ? src : "auto", ts);
    }

    public static StoredCanProfile load(File file) {
        if (file == null || !file.isFile()) {
            return null;
        }
        long len = file.length();
        if (len <= 0L || len > MAX_FILE_BYTES) {
            return null;
        }
        String text = readUtf8(file);
        return parseJson(text);
    }

    public static boolean save(File file, StoredCanProfile sp) {
        if (file == null || sp == null) {
            return false;
        }
        return writeUtf8Atomic(file, toJson(sp));
    }

    public static boolean writeStatus(File file, String statusText) {
        if (file == null || statusText == null) {
            return false;
        }
        return writeUtf8Atomic(file, statusText);
    }

    private static boolean writeUtf8Atomic(File file, String content) {
        File parent = file.getParentFile();
        if (parent != null && !parent.exists()) {
            parent.mkdirs();
        }
        File tmp = new File(file.getParentFile(), file.getName() + ".tmp");
        FileOutputStream fos = null;
        try {
            fos = new FileOutputStream(tmp, false);
            fos.write(content.getBytes("UTF-8"));
            fos.flush();
            try {
                fos.getFD().sync();
            } catch (Throwable ignored) {
            }
            fos.close();
            fos = null;
            tmp.setReadable(true, false);
            if (!tmp.renameTo(file)) {
                if (file.exists()) {
                    file.delete();
                }
                if (!tmp.renameTo(file)) {
                    return false;
                }
            }
            file.setReadable(true, false);
            return true;
        } catch (Throwable ignored) {
            try {
                if (tmp.exists()) tmp.delete();
            } catch (Throwable ignored2) {
            }
            return false;
        } finally {
            if (fos != null) {
                try { fos.close(); } catch (Throwable ignored) {}
            }
        }
    }

    private static String readUtf8(File file) {
        FileInputStream fis = null;
        try {
            fis = new FileInputStream(file);
            ByteArrayOutputStream baos = new ByteArrayOutputStream();
            byte[] buf = new byte[1024];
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

    private static Map<String, String> parseSimpleJson(String s) {
        int n = s.length();
        int i = skipWs(s, 0, n);
        if (i >= n || s.charAt(i) != '{') {
            return null;
        }
        i++;
        Map<String, String> out = new HashMap<String, String>();
        while (i < n) {
            i = skipWs(s, i, n);
            if (i >= n) return null;
            char c = s.charAt(i);
            if (c == '}') return out;
            if (c == ',') {
                i++;
                continue;
            }
            if (c != '"') return null;
            int[] p = new int[] { i };
            String k = readStr(s, p, n);
            if (k == null) return null;
            i = skipWs(s, p[0], n);
            if (i >= n || s.charAt(i) != ':') return null;
            i = skipWs(s, i + 1, n);
            if (i >= n) return null;
            if (s.charAt(i) == '"') {
                p[0] = i;
                String v = readStr(s, p, n);
                if (v == null) return null;
                out.put(k, v);
                i = p[0];
            } else {
                int start = i;
                while (i < n) {
                    char tc = s.charAt(i);
                    if (tc == ',' || tc == '}' || tc <= ' ') break;
                    i++;
                }
                if (i == start) return null;
                out.put(k, s.substring(start, i));
            }
        }
        return null;
    }

    private static int skipWs(String s, int i, int n) {
        while (i < n) {
            char c = s.charAt(i);
            if (c != ' ' && c != '\t' && c != '\r' && c != '\n' && c != '\uFEFF') break;
            i++;
        }
        return i;
    }

    private static String readStr(String s, int[] p, int n) {
        int i = p[0];
        if (i >= n || s.charAt(i) != '"') return null;
        i++;
        StringBuilder sb = new StringBuilder();
        while (i < n) {
            char c = s.charAt(i++);
            if (c == '"') {
                p[0] = i;
                return sb.toString();
            }
            if (c == '\\') {
                if (i >= n) return null;
                sb.append(s.charAt(i++));
            } else {
                sb.append(c);
            }
        }
        return null;
    }

    private static String escapeJson(String s) {
        StringBuilder sb = new StringBuilder(s.length());
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            if (c == '"' || c == '\\') sb.append('\\').append(c);
            else if (c >= ' ') sb.append(c);
        }
        return sb.toString();
    }

    private static Integer parseOptInt(String s) {
        if (s == null) return null;
        try {
            return Integer.valueOf(Integer.parseInt(s.trim()));
        } catch (NumberFormatException ignored) {
            return null;
        }
    }

    private static int parseInt(String s, int def) {
        Integer v = parseOptInt(s);
        return v != null ? v.intValue() : def;
    }

    private static long parseLong(String s, long def) {
        if (s == null) return def;
        try {
            return Long.parseLong(s.trim());
        } catch (NumberFormatException ignored) {
            return def;
        }
    }
}
