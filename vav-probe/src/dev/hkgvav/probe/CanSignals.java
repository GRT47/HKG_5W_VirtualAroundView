package dev.hkgvav.probe;

import java.util.Locale;

/**
 * Decodes HSCAN records relevant to odometry and parking according to the active VehicleProfile
 * (with optional zero-alloc runtime auto-detection fallback for IKPE2/tcc803x vehicles).
 * Pure Java so it can be unit-tested on the host without Android dependencies.
 */
public final class CanSignals implements HscanFramer.RecordListener {
    // Canonical internal signal IDs dispatched to TelemetrySink regardless of wire fn code.
    public static final int FN_EV_CP2 = 0x11;
    public static final int FN_VCU1 = 0x21;
    public static final int FN_WHL_SPD11 = 0x29;
    public static final int FN_PAS11 = 0x3B;
    public static final int FN_ESP12 = 0x3E;
    public static final int FN_SAS11 = 0x46;

    public interface TelemetrySink {
        void onRelevantRecord(int fn, Snapshot snap, long tMs);
    }

    public static final class Snapshot {
        public int rawFn = -1;
        public int gear = -1;
        public int ready = -1;
        public double whlFl = Double.NaN;
        public double whlFr = Double.NaN;
        public double whlRl = Double.NaN;
        public double whlRr = Double.NaN;
        public double sasDeg = Double.NaN;
        public int sasSpd = -1;
        public double evSpeedKph = Double.NaN;
        public double brakeBar = Double.NaN;
        public String pas11Hex = "";
    }

    private static final char[] HEX_DIGITS = "0123456789abcdef".toCharArray();
    private static final String ZERO_PAS11_HEX = "00000000";

    private VehicleProfile profile;
    private final boolean autoDetect;
    private final Snapshot probeSnap = new Snapshot();
    private int autoNiroBadWhl;
    private int autoIkpeGoodWhl;
    private int autoIkpeGoodSas;

    private final Snapshot current = new Snapshot();
    private final Snapshot sinkSnap = new Snapshot();
    private final long[] fnCounts = new long[256];
    private final long[] fnNonZero = new long[256];
    private final boolean[] seenGear = new boolean[16];

    private TelemetrySink sink;
    private double whlMin = Double.POSITIVE_INFINITY;
    private double whlMax = Double.NEGATIVE_INFINITY;
    private double sasMin = Double.POSITIVE_INFINITY;
    private double sasMax = Double.NEGATIVE_INFINITY;

    public CanSignals() {
        this(VehicleProfile.NIRO_EV, false);
    }

    public CanSignals(VehicleProfile initialProfile, boolean autoDetect) {
        this.profile = (initialProfile != null) ? initialProfile : VehicleProfile.NIRO_EV;
        this.autoDetect = autoDetect;
    }

    public synchronized VehicleProfile profile() {
        return profile;
    }

    public synchronized void setProfile(VehicleProfile p) {
        if (p == null || p == this.profile) {
            return;
        }
        switchProfileLocked(p);
    }

    private void switchProfileLocked(VehicleProfile next) {
        this.profile = next;
        this.autoNiroBadWhl = 0;
        this.autoIkpeGoodWhl = 0;
        this.autoIkpeGoodSas = 0;
        this.current.rawFn = -1;
        this.current.gear = -1;
        this.current.ready = -1;
        this.current.whlFl = Double.NaN;
        this.current.whlFr = Double.NaN;
        this.current.whlRl = Double.NaN;
        this.current.whlRr = Double.NaN;
        this.current.sasDeg = Double.NaN;
        this.current.sasSpd = -1;
        this.current.evSpeedKph = Double.NaN;
        this.current.brakeBar = Double.NaN;
        this.current.pas11Hex = "";
        this.whlMin = Double.POSITIVE_INFINITY;
        this.whlMax = Double.NEGATIVE_INFINITY;
        this.sasMin = Double.POSITIVE_INFINITY;
        this.sasMax = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < seenGear.length; i++) {
            seenGear[i] = false;
        }
    }

    public synchronized void setSink(TelemetrySink sink) {
        this.sink = sink;
    }

    @Override
    public synchronized void onRecord(int fn, byte[] buf, int off, int len, long tMs) {
        fn &= 0xFF;
        fnCounts[fn]++;
        if (buf == null || off < 0 || len <= 0 || off + len > buf.length) {
            return;
        }
        boolean nz = false;
        for (int i = 0; i < len; i++) {
            if (buf[off + i] != 0) {
                nz = true;
                break;
            }
        }
        if (nz) {
            fnNonZero[fn]++;
        }

        if (autoDetect && profile == VehicleProfile.NIRO_EV) {
            if (fn == VehicleProfile.NIRO_EV.fnWhlSpd11 && len >= 8) {
                probeSnap.whlFl = decodeWhl(buf, off);
                probeSnap.whlFr = decodeWhl(buf, off + 2);
                probeSnap.whlRl = decodeWhl(buf, off + 4);
                probeSnap.whlRr = decodeWhl(buf, off + 6);
                if (!OdometryTracker.isWheelSamplePlausible(probeSnap)) {
                    autoNiroBadWhl++;
                } else {
                    autoNiroBadWhl = 0;
                }
            } else if (fn == VehicleProfile.IKPE2.fnWhlSpd11 && len >= 8) {
                probeSnap.whlFl = decodeWhl(buf, off);
                probeSnap.whlFr = decodeWhl(buf, off + 2);
                probeSnap.whlRl = decodeWhl(buf, off + 4);
                probeSnap.whlRr = decodeWhl(buf, off + 6);
                if (OdometryTracker.isWheelSamplePlausible(probeSnap)) {
                    autoIkpeGoodWhl++;
                }
            } else if (fn == VehicleProfile.IKPE2.fnSas11 && len >= 5) {
                if ((buf[off + 3] & 0xFF) == 0x07) {
                    autoIkpeGoodSas++;
                }
            }
            if (autoNiroBadWhl >= OdometryTracker.CAN_INCOMPAT_THRESHOLD
                    && autoIkpeGoodWhl >= 3
                    && autoIkpeGoodSas >= 3) {
                switchProfileLocked(VehicleProfile.IKPE2);
            }
        }

        int canonicalFn = -1;
        if (fn == profile.fnWhlSpd11) {
            if (len >= 8) {
                current.whlFl = decodeWhl(buf, off);
                current.whlFr = decodeWhl(buf, off + 2);
                current.whlRl = decodeWhl(buf, off + 4);
                current.whlRr = decodeWhl(buf, off + 6);
                updateWhlBounds(current.whlFl);
                updateWhlBounds(current.whlFr);
                updateWhlBounds(current.whlRl);
                updateWhlBounds(current.whlRr);
                canonicalFn = FN_WHL_SPD11;
            }
        } else if (fn == profile.fnSas11) {
            if (len >= 5) {
                int raw = (buf[off] & 0xFF) | ((buf[off + 1] & 0xFF) << 8);
                if ((raw & 0x8000) != 0) {
                    raw -= 0x10000;
                }
                current.sasDeg = raw * 0.1;
                current.sasSpd = (buf[off + 2] & 0xFF) * 4;
                if (current.sasDeg < sasMin) sasMin = current.sasDeg;
                if (current.sasDeg > sasMax) sasMax = current.sasDeg;
                canonicalFn = FN_SAS11;
            }
        } else if (fn == profile.fnGear) {
            int g = profile.decodeGear(fn, buf, off, len);
            if (g >= 0) {
                current.gear = g;
                int r = profile.decodeReady(fn, buf, off, len);
                if (r >= 0) {
                    current.ready = r;
                }
                seenGear[g & 0x0F] = true;
                canonicalFn = FN_VCU1;
            }
        } else if (profile.fnSpeed >= 0 && fn == profile.fnSpeed) {
            if (len >= 2) {
                int raw = (buf[off] & 0xFF) | ((buf[off + 1] & 0x01) << 8);
                current.evSpeedKph = (raw == 511) ? Double.NaN : (raw * 0.5);
                canonicalFn = FN_EV_CP2;
            }
        } else if (profile.fnEsp12 >= 0 && fn == profile.fnEsp12) {
            if (len >= 5) {
                int raw = ((buf[off + 4] & 0x3F) << 6) | ((buf[off + 3] & 0xFF) >> 2);
                current.brakeBar = (raw == 4095) ? Double.NaN : (raw * 0.1);
                canonicalFn = FN_ESP12;
            }
        } else if (profile.fnPas11 >= 0 && fn == profile.fnPas11) {
            current.pas11Hex = (!nz && len == 4) ? ZERO_PAS11_HEX : toHex(buf, off, len);
            canonicalFn = FN_PAS11;
        }

        if (canonicalFn >= 0 && sink != null) {
            current.rawFn = fn;
            copyInto(sinkSnap);
            sink.onRelevantRecord(canonicalFn, sinkSnap, tMs);
        }
    }

    private static double decodeWhl(byte[] buf, int idx) {
        int raw = ((buf[idx] & 0xFF) | ((buf[idx + 1] & 0xFF) << 8)) & 0x3FFF;
        return raw * 0.03125;
    }

    private void updateWhlBounds(double v) {
        if (v < whlMin) whlMin = v;
        if (v > whlMax) whlMax = v;
    }

    public synchronized Snapshot snapshot() {
        Snapshot s = new Snapshot();
        copyInto(s);
        return s;
    }

    public synchronized void snapshotInto(Snapshot dst) {
        if (dst != null) {
            copyInto(dst);
        }
    }

    private void copyInto(Snapshot s) {
        s.rawFn = current.rawFn;
        s.gear = current.gear;
        s.ready = current.ready;
        s.whlFl = current.whlFl;
        s.whlFr = current.whlFr;
        s.whlRl = current.whlRl;
        s.whlRr = current.whlRr;
        s.sasDeg = current.sasDeg;
        s.sasSpd = current.sasSpd;
        s.evSpeedKph = current.evSpeedKph;
        s.brakeBar = current.brakeBar;
        s.pas11Hex = current.pas11Hex;
    }

    public synchronized long fnCount(int fn) {
        return (fn >= 0 && fn < 256) ? fnCounts[fn] : 0;
    }

    public synchronized long fnNonZeroCount(int fn) {
        return (fn >= 0 && fn < 256) ? fnNonZero[fn] : 0;
    }

    public synchronized double whlMinKph() {
        return whlMin == Double.POSITIVE_INFINITY ? Double.NaN : whlMin;
    }

    public synchronized double whlMaxKph() {
        return whlMax == Double.NEGATIVE_INFINITY ? Double.NaN : whlMax;
    }

    public synchronized double sasMinDeg() {
        return sasMin == Double.POSITIVE_INFINITY ? Double.NaN : sasMin;
    }

    public synchronized double sasMaxDeg() {
        return sasMax == Double.NEGATIVE_INFINITY ? Double.NaN : sasMax;
    }

    public synchronized String summaryText() {
        StringBuilder sb = new StringBuilder();
        sb.append("can_profile=").append(profile.id).append('\n');
        int fnWhl = profile.fnWhlSpd11;
        int fnSas = profile.fnSas11;
        int fnG = profile.fnGear;
        sb.append(String.format(Locale.US,
                "WHL_SPD11(0x%02X): count=%d nz=%d range=[%.3f, %.3f] kph\n",
                fnWhl, fnCounts[fnWhl], fnNonZero[fnWhl], whlMinKph(), whlMaxKph()));
        sb.append(String.format(Locale.US,
                "SAS11(0x%02X):     count=%d nz=%d range=[%.1f, %.1f] deg\n",
                fnSas, fnCounts[fnSas], fnNonZero[fnSas], sasMinDeg(), sasMaxDeg()));
        sb.append(String.format(Locale.US,
                "%s(0x%02X):      count=%d nz=%d gears=",
                (profile == VehicleProfile.NIRO_EV) ? "VCU1" : "GEAR",
                fnG, fnCounts[fnG], fnNonZero[fnG]));
        boolean anyGear = false;
        for (int g = 0; g < 16; g++) {
            if (seenGear[g]) {
                if (anyGear) sb.append(',');
                sb.append(g);
                anyGear = true;
            }
        }
        if (!anyGear) sb.append("none");
        sb.append('\n');
        if (profile.fnEsp12 >= 0) {
            sb.append(String.format(Locale.US,
                    "ESP12(0x%02X):     count=%d nz=%d\n",
                    profile.fnEsp12, fnCounts[profile.fnEsp12], fnNonZero[profile.fnEsp12]));
        }
        if (profile.fnPas11 >= 0) {
            sb.append(String.format(Locale.US,
                    "PAS11(0x%02X):     count=%d nz=%d last=%s\n",
                    profile.fnPas11, fnCounts[profile.fnPas11], fnNonZero[profile.fnPas11], current.pas11Hex));
        }
        if (profile.fnSpeed >= 0) {
            sb.append(String.format(Locale.US,
                    "EV_CP2(0x%02X):    count=%d nz=%d\n",
                    profile.fnSpeed, fnCounts[profile.fnSpeed], fnNonZero[profile.fnSpeed]));
        }
        sb.append("Active fn codes:");
        for (int fn = 0; fn < 256; fn++) {
            if (fnCounts[fn] > 0) {
                sb.append(String.format(Locale.US, " 0x%02X:%d(%d)", fn, fnCounts[fn], fnNonZero[fn]));
            }
        }
        sb.append('\n');
        return sb.toString();
    }

    public static String toHex(byte[] b, int off, int len) {
        if (b == null || len <= 0) return "";
        char[] out = new char[len * 2];
        for (int i = 0; i < len; i++) {
            int v = b[off + i] & 0xFF;
            out[i * 2] = HEX_DIGITS[v >>> 4];
            out[i * 2 + 1] = HEX_DIGITS[v & 0x0F];
        }
        return new String(out);
    }
}
