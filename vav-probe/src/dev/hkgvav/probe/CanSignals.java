package dev.hkgvav.probe;

import java.util.Locale;

/**
 * Decodes HSCAN records relevant to odometry and parking according to the active VehicleProfile
 * (with zero-alloc multi-profile liveness + signature auto-detection across built-in and learned maps).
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

    public static final int DEAD_ZERO_THRESHOLD = 10;
    public static final int MIN_CAND_LIVE_OK = 3;
    public static final int MIN_DEAD_SWITCH_CHANGES = 2;
    private static final int MAX_CANDIDATES = 4;

    private static final class ProfileHealth {
        VehicleProfile profile;
        int whlBadStreak;
        int whlZeroStreak;
        int sasZeroStreak;
        int whlLiveOk;
        int sasLiveOk;
        int frameChanged;
        int gearSeenMask;
        boolean hasLastWhlSig;
        long lastWhlSig;
        boolean hasLastSasSig;
        long lastSasSig;

        void resetCounters() {
            whlBadStreak = 0;
            whlZeroStreak = 0;
            sasZeroStreak = 0;
            whlLiveOk = 0;
            sasLiveOk = 0;
            frameChanged = 0;
            gearSeenMask = 0;
            hasLastWhlSig = false;
            lastWhlSig = 0L;
            hasLastSasSig = false;
            lastSasSig = 0L;
        }
    }

    public interface TelemetrySink {
        void onRelevantRecord(int fn, Snapshot snap, long tMs);
    }

    public static final class Snapshot {
        public int rawFn = -1;
        public int rawGearByte = -1;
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
    private volatile boolean autoDetect;
    private final Snapshot probeSnap = new Snapshot();
    private final ProfileHealth[] candidates = new ProfileHealth[MAX_CANDIDATES];
    private int candidateCount;
    private VehicleProfile learnedCandidate;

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
        for (int i = 0; i < MAX_CANDIDATES; i++) {
            candidates[i] = new ProfileHealth();
        }
        rebuildCandidatesLocked();
    }

    public synchronized boolean isAutoDetect() {
        return autoDetect;
    }

    public synchronized void setAutoDetect(boolean enabled) {
        if (this.autoDetect == enabled) {
            return;
        }
        this.autoDetect = enabled;
        resetCandidateCountersLocked();
    }

    public synchronized void setLearnedCandidate(VehicleProfile learned) {
        this.learnedCandidate = (learned != null && learned.isLearned) ? learned : null;
        rebuildCandidatesLocked();
    }

    private void rebuildCandidatesLocked() {
        candidateCount = 0;
        for (int i = 0; i < VehicleProfile.ALL_PROFILES.length && candidateCount < MAX_CANDIDATES; i++) {
            candidates[candidateCount].profile = VehicleProfile.ALL_PROFILES[i];
            candidates[candidateCount].resetCounters();
            candidateCount++;
        }
        if (learnedCandidate != null && candidateCount < MAX_CANDIDATES) {
            candidates[candidateCount].profile = learnedCandidate;
            candidates[candidateCount].resetCounters();
            candidateCount++;
        }
        if (profile != null && findCandidateLocked(profile.id) < 0 && candidateCount < MAX_CANDIDATES) {
            candidates[candidateCount].profile = profile;
            candidates[candidateCount].resetCounters();
            candidateCount++;
        }
    }

    private void resetCandidateCountersLocked() {
        for (int i = 0; i < candidateCount; i++) {
            candidates[i].resetCounters();
        }
    }

    private int findCandidateLocked(String id) {
        if (id == null) return -1;
        for (int i = 0; i < candidateCount; i++) {
            if (candidates[i].profile != null && id.equals(candidates[i].profile.id)) {
                return i;
            }
        }
        return -1;
    }

    public synchronized VehicleProfile profile() {
        return profile;
    }

    public synchronized void setProfile(VehicleProfile p) {
        if (p == null || p == this.profile) {
            return;
        }
        if (p.isLearned) {
            this.learnedCandidate = p;
        }
        switchProfileLocked(p);
    }

    private void switchProfileLocked(VehicleProfile next) {
        this.profile = next;
        rebuildCandidatesLocked();
        this.current.rawFn = -1;
        this.current.rawGearByte = -1;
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

        if (autoDetect && candidateCount > 1) {
            evaluateAutoDetectLocked(fn, buf, off, len, nz);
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
                current.sasDeg = raw * 0.1 * profile.sasSign;
                current.sasSpd = (buf[off + 2] & 0xFF) * 4;
                if (current.sasDeg < sasMin) sasMin = current.sasDeg;
                if (current.sasDeg > sasMax) sasMax = current.sasDeg;
                canonicalFn = FN_SAS11;
            }
        } else if (fn == profile.fnGear) {
            int g = profile.decodeGear(fn, buf, off, len);
            if (g >= 0) {
                current.gear = g;
                current.rawGearByte = buf[off + profile.gearByteIndex] & 0xFF;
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

    private void evaluateAutoDetectLocked(int fn, byte[] buf, int off, int len, boolean nz) {
        long sig = packSig64(buf, off, len);
        int curIdx = -1;
        for (int i = 0; i < candidateCount; i++) {
            ProfileHealth h = candidates[i];
            VehicleProfile vp = h.profile;
            if (vp == null) continue;
            if (vp.id.equals(profile.id)) {
                curIdx = i;
            }
            if (fn == vp.fnWhlSpd11 && len >= 8) {
                if (h.hasLastWhlSig && h.lastWhlSig != sig && h.frameChanged < 1000000) {
                    h.frameChanged++;
                }
                h.lastWhlSig = sig;
                h.hasLastWhlSig = true;
                if (!nz) {
                    h.whlZeroStreak++;
                    h.whlBadStreak = 0;
                } else {
                    probeSnap.whlFl = decodeWhl(buf, off);
                    probeSnap.whlFr = decodeWhl(buf, off + 2);
                    probeSnap.whlRl = decodeWhl(buf, off + 4);
                    probeSnap.whlRr = decodeWhl(buf, off + 6);
                    h.whlZeroStreak = 0;
                    if (!OdometryTracker.isWheelSamplePlausible(probeSnap)) {
                        h.whlBadStreak++;
                    } else {
                        h.whlBadStreak = 0;
                        if (h.whlLiveOk < 1000000) h.whlLiveOk++;
                    }
                }
            }
            if (fn == vp.fnSas11 && len >= 5) {
                if (h.hasLastSasSig && h.lastSasSig != sig && h.frameChanged < 1000000) {
                    h.frameChanged++;
                }
                h.lastSasSig = sig;
                h.hasLastSasSig = true;
                if (!nz) {
                    h.sasZeroStreak++;
                } else {
                    h.sasZeroStreak = 0;
                    int raw = (buf[off] & 0xFF) | ((buf[off + 1] & 0xFF) << 8);
                    if ((raw & 0x8000) != 0) raw -= 0x10000;
                    double deg = raw * 0.1 * vp.sasSign;
                    boolean sigOk = vp.isLearned ? (Math.abs(deg) <= 720.0)
                            : ((buf[off + 3] & 0xFF) == 0x07 && Math.abs(deg) <= 720.0);
                    if (sigOk && h.sasLiveOk < 1000000) {
                        h.sasLiveOk++;
                    }
                }
            }
            if (fn == vp.fnGear) {
                int g = vp.decodeGear(fn, buf, off, len);
                if (g == 0 || g == 5 || g == 6 || g == 7) {
                    h.gearSeenMask |= (1 << g);
                }
            }
        }
        if (curIdx < 0) return;
        ProfileHealth cur = candidates[curIdx];
        boolean badGarbage = cur.whlBadStreak >= OdometryTracker.CAN_INCOMPAT_THRESHOLD;
        boolean deadZero = cur.whlZeroStreak >= DEAD_ZERO_THRESHOLD
                && cur.sasZeroStreak >= DEAD_ZERO_THRESHOLD;
        if (!badGarbage && !deadZero) {
            return;
        }
        int bestIdx = -1;
        int bestScore = -1;
        for (int i = 0; i < candidateCount; i++) {
            if (i == curIdx) continue;
            ProfileHealth h = candidates[i];
            if (h.profile == null) continue;
            if (h.whlLiveOk < MIN_CAND_LIVE_OK || h.sasLiveOk < MIN_CAND_LIVE_OK) continue;
            if (!badGarbage && h.frameChanged < MIN_DEAD_SWITCH_CHANGES) continue;
            int score = Math.min(h.whlLiveOk, 100) + Math.min(h.sasLiveOk, 100)
                    + Integer.bitCount(h.gearSeenMask) * 8
                    + (h.frameChanged >= MIN_DEAD_SWITCH_CHANGES ? 15 : 0);
            if (score > bestScore) {
                bestScore = score;
                bestIdx = i;
            }
        }
        if (bestIdx >= 0) {
            switchProfileLocked(candidates[bestIdx].profile);
        }
    }

    private static long packSig64(byte[] buf, int off, int len) {
        long sig = 0L;
        int lim = Math.min(len, 8);
        for (int i = 0; i < lim; i++) {
            sig = (sig << 8) | (buf[off + i] & 0xFFL);
        }
        return sig;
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
        s.rawGearByte = current.rawGearByte;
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
                (profile.id.equals("de22ev")) ? "VCU1" : "GEAR",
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
