package dev.hkgvav.probe;

import java.util.Locale;

/**
 * Pure-Java guided CAN learning state machine for discovering HSCAN mux mappings
 * on unknown HKMC Gen5W vehicles without needing developer log patching.
 *
 * Phase 1 (parked / safe):
 *   GEAR_P -> GEAR_R -> GEAR_N -> GEAR_D -> GEAR_P2  (finds fnGear, byte, bitShift, P/R/N/D codes)
 *   SAS_CENTER -> SAS_LEFT -> SAS_RIGHT              (finds fnSas11, polarity sasSign)
 * Phase 2 (slow roll in safe flat space):
 *   WHL_DRIVE -> WHL_REV                             (finds fnWhlSpd11)
 *
 * Zero android.* dependencies so HostTests verifies CN7, DE22EV, and unknown 3rd-car buses.
 */
public final class CanLearner implements HscanFramer.RecordListener {
    public static final int STEP_IDLE = 0;
    public static final int STEP_GEAR_P = 1;
    public static final int STEP_GEAR_R = 2;
    public static final int STEP_GEAR_N = 3;
    public static final int STEP_GEAR_D = 4;
    public static final int STEP_GEAR_P2 = 5;
    public static final int STEP_SAS_CENTER = 6;
    public static final int STEP_SAS_LEFT = 7;
    public static final int STEP_SAS_RIGHT = 8;
    public static final int STEP_WHL_DRIVE = 9;
    public static final int STEP_WHL_REV = 10;
    public static final int STEP_DONE = 11;
    public static final int STEP_FAILED = 12;

    public static final int TOTAL_STEPS = 10;

    private static final int MAX_FN = 256;
    private static final int MAX_GEAR_BYTES = 8;
    private static final int NUM_SHIFTS = 5; // 0..4 (covers nibble-aligned 0,4 and bit-shifted e.g. Niro EV 3)
    private static final int GEAR_SLOTS = MAX_FN * MAX_GEAR_BYTES * NUM_SHIFTS;

    private static final long GEAR_P_HOLD_MS = 2500L;
    private static final long GEAR_R_HOLD_MS = 1400L;
    private static final long GEAR_N_HOLD_MS = 1400L;
    private static final long GEAR_D_HOLD_MS = 1400L;
    private static final long GEAR_P2_HOLD_MS = 1000L;
    private static final long SAS_CENTER_HOLD_MS = 1800L;
    private static final long SAS_TURN_HOLD_MS = 700L;
    private static final long SAS_NON_B307_GRACE_MS = 1200L;
    private static final long WHL_STOP_HOLD_MS = 600L;
    private static final long STEP_TIMEOUT_MS = 45000L;

    private static final double SAS_CENTER_MAX_SPREAD_DEG = 15.0;
    private static final double SAS_CENTER_MAX_ABS_DEG = 120.0;
    private static final double SAS_MIN_EXCURSION_DEG = 90.0;
    private static final double SAS_MAX_EXCURSION_DEG = 720.0;
    private static final double SAS_MAX_STEP_JUMP_DEG = 100.0;

    private static final double WHL_PARK_MAX_KPH = 0.5;
    private static final double WHL_MOVE_MIN_KPH = 1.5;
    private static final double WHL_MOVE_MAX_KPH = 30.0;
    private static final int WHL_MIN_MOVE_FRAMES = 3;

    private int step = STEP_IDLE;
    private long stepStartMs;
    private boolean reverseActive;
    private boolean reverseSeenInR;
    private long rHoldStartMs = -1L;
    private String failReason = "";

    // Gear candidate table (flat arrays, allocated once per active learner)
    private final byte[] gLen = new byte[MAX_FN];
    private final byte[] gState = new byte[GEAR_SLOTS]; // 0=unseen, 1=const in P, 2=bad, 3=alive R, 4=alive N, 5=alive D, 6=matched P2
    private final byte[] gPVal = new byte[GEAR_SLOTS];
    private final byte[] gRVal = new byte[GEAR_SLOTS];
    private final byte[] gNVal = new byte[GEAR_SLOTS];
    private final byte[] gDVal = new byte[GEAR_SLOTS];
    private final long[] gChangeMs = new long[GEAR_SLOTS];
    private int gearPFrames;

    // SAS candidate table
    private final boolean[] sSeen = new boolean[MAX_FN];
    private final boolean[] sAlive = new boolean[MAX_FN];
    private final boolean[] sHasB307 = new boolean[MAX_FN];
    private final double[] sCMin = new double[MAX_FN];
    private final double[] sCMax = new double[MAX_FN];
    private final double[] sCBase = new double[MAX_FN];
    private final double[] sPrevDeg = new double[MAX_FN];
    private final boolean[] sHasPrev = new boolean[MAX_FN];
    private final double[] sLeftPeak = new double[MAX_FN];
    private final double[] sRightPeak = new double[MAX_FN];
    private final long[] sLeftHoldStartMs = new long[MAX_FN];
    private final long[] sRightHoldStartMs = new long[MAX_FN];
    private final int[] sJumpFails = new int[MAX_FN];
    private final int[] sCenterCount = new int[MAX_FN];
    private int sasCenterFrames;

    // WHL candidate table
    private final boolean[] wSeenInP = new boolean[MAX_FN];
    private final double[] wParkMax = new double[MAX_FN];
    private final boolean[] wEligible = new boolean[MAX_FN];
    private final int[] wMoveStreak = new int[MAX_FN];
    private final boolean[] wDriveMoved = new boolean[MAX_FN];
    private final boolean[] wRevMoved = new boolean[MAX_FN];
    private final int[] wMoveOkCount = new int[MAX_FN];
    private final int[] wChanges = new int[MAX_FN];
    private final long[] wLastSig = new long[MAX_FN];
    private final boolean[] wHasSig = new boolean[MAX_FN];
    private final long[] wStopStartMs = new long[MAX_FN];
    private final CanSignals.Snapshot tmpSnap = new CanSignals.Snapshot();

    // Locked results
    private int resFnGear = -1;
    private int resGearByte = -1;
    private int resGearShift = -1;
    private int resGearMinLen = 2;
    private int resGearP = 0;
    private int resGearR = 7;
    private int resGearN = 6;
    private int resGearD = 5;

    private int resFnSas = -1;
    private int resSasSign = 1;

    private int resFnWhl = -1;

    private long learnedAtMs;

    private final VehicleProfile expected;

    public CanLearner() {
        this(null);
    }

    public CanLearner(VehicleProfile expected) {
        this.expected = expected;
    }

    public synchronized void start(long nowMs) {
        resetArrays();
        this.step = STEP_GEAR_P;
        this.stepStartMs = nowMs;
        this.reverseActive = false;
        this.reverseSeenInR = false;
        this.rHoldStartMs = -1L;
        this.failReason = "";
        this.gearPFrames = 0;
        this.sasCenterFrames = 0;
        this.resFnGear = -1;
        this.resGearByte = -1;
        this.resGearShift = -1;
        this.resGearMinLen = 2;
        this.resFnSas = -1;
        this.resSasSign = 1;
        this.resFnWhl = -1;
        this.learnedAtMs = 0L;
    }

    public synchronized void cancel(String reason) {
        if (step == STEP_IDLE || step == STEP_DONE || step == STEP_FAILED) {
            return;
        }
        this.step = STEP_FAILED;
        this.failReason = (reason != null && reason.length() > 0) ? reason : "사용자가 학습을 취소했습니다.";
    }

    private void resetArrays() {
        for (int i = 0; i < MAX_FN; i++) {
            gLen[i] = 0;
            sSeen[i] = false;
            sAlive[i] = false;
            sHasB307[i] = false;
            sCMin[i] = Double.POSITIVE_INFINITY;
            sCMax[i] = Double.NEGATIVE_INFINITY;
            sCBase[i] = 0.0;
            sPrevDeg[i] = 0.0;
            sHasPrev[i] = false;
            sLeftPeak[i] = 0.0;
            sRightPeak[i] = 0.0;
            sLeftHoldStartMs[i] = -1L;
            sRightHoldStartMs[i] = -1L;
            sJumpFails[i] = 0;
            sCenterCount[i] = 0;
            wSeenInP[i] = false;
            wParkMax[i] = 0.0;
            wEligible[i] = false;
            wMoveStreak[i] = 0;
            wDriveMoved[i] = false;
            wRevMoved[i] = false;
            wMoveOkCount[i] = 0;
            wChanges[i] = 0;
            wLastSig[i] = 0L;
            wHasSig[i] = false;
            wStopStartMs[i] = -1L;
        }
        for (int i = 0; i < GEAR_SLOTS; i++) {
            gState[i] = 0;
            gPVal[i] = 0;
            gRVal[i] = 0;
            gNVal[i] = 0;
            gDVal[i] = 0;
            gChangeMs[i] = -1L;
        }
    }

    public synchronized int step() {
        return step;
    }

    public synchronized boolean isActive() {
        return step >= STEP_GEAR_P && step <= STEP_WHL_REV;
    }

    public synchronized boolean isDone() {
        return step == STEP_DONE;
    }

    public synchronized boolean isFailed() {
        return step == STEP_FAILED;
    }

    public synchronized String failReason() {
        return failReason;
    }

    public synchronized void setReverseActive(boolean rev, long tMs) {
        this.reverseActive = rev;
        if (step == STEP_GEAR_R && rev && expected == null) {
            this.reverseSeenInR = true;
            if (this.rHoldStartMs < 0L) {
                this.rHoldStartMs = tMs;
            }
        }
    }

    public synchronized void tick(long nowMs, boolean revActive) {
        setReverseActive(revActive, nowMs);
        if (!isActive()) {
            return;
        }
        if (step == STEP_GEAR_P) {
            if ((nowMs - stepStartMs) >= GEAR_P_HOLD_MS && gearPFrames >= 5) {
                enterStep(STEP_GEAR_R, nowMs);
                if (reverseActive && expected == null) {
                    reverseSeenInR = true;
                    rHoldStartMs = nowMs;
                }
                return;
            }
        } else if (step == STEP_GEAR_R) {
            if (rHoldStartMs >= 0L && (nowMs - rHoldStartMs) >= GEAR_R_HOLD_MS) {
                int survivors = finalizeGearR();
                if (survivors > 0) {
                    enterStep(STEP_GEAR_N, nowMs);
                    return;
                }
            }
        } else if (step == STEP_GEAR_N) {
            // On CN7 the OEM rear UI stays active in N/D. Use the verified selector instead.
            if (expected != null || !reverseActive || !reverseSeenInR) {
                int survivors = checkGearNDReady(4, nowMs, GEAR_N_HOLD_MS);
                if (survivors > 0) {
                    enterStep(STEP_GEAR_D, nowMs);
                    return;
                }
            }
        } else if (step == STEP_GEAR_D) {
            int survivors = checkGearNDReady(5, nowMs, GEAR_D_HOLD_MS);
            if (survivors > 0) {
                enterStep(STEP_GEAR_P2, nowMs);
                return;
            }
        } else if (step == STEP_GEAR_P2) {
            if (checkGearP2Ready(nowMs)) {
                enterStep(STEP_SAS_CENTER, nowMs);
                return;
            }
        } else if (step == STEP_SAS_CENTER) {
            if ((nowMs - stepStartMs) >= SAS_CENTER_HOLD_MS && sasCenterFrames >= 5) {
                int alive = finalizeSasCenter();
                if (alive <= 0) {
                    fail("핸들 정중앙 기준 신호를 찾지 못했습니다.");
                    return;
                }
                enterStep(STEP_SAS_LEFT, nowMs);
                return;
            }
        } else if (step == STEP_SAS_LEFT) {
            if (checkSasTurnReady(true, nowMs)) {
                enterStep(STEP_SAS_RIGHT, nowMs);
                return;
            }
        } else if (step == STEP_SAS_RIGHT) {
            if (checkSasTurnReady(false, nowMs)) {
                if (finalizeSasRight()) {
                    enterStep(STEP_WHL_DRIVE, nowMs);
                    return;
                }
            }
        } else if (step == STEP_WHL_DRIVE) {
            if (checkWhlStopReady(false, nowMs)) {
                for (int i = 0; i < MAX_FN; i++) {
                    wMoveStreak[i] = 0;
                    wStopStartMs[i] = -1L;
                }
                enterStep(STEP_WHL_REV, nowMs);
                return;
            }
        } else if (step == STEP_WHL_REV) {
            if (checkWhlStopReady(true, nowMs)) {
                if (finalizeWhl(nowMs)) {
                    if (expected != null && (resFnWhl != expected.fnWhlSpd11
                            || resFnSas != expected.fnSas11 || resSasSign != expected.sasSign)) {
                        fail("기존 차량 신호와 학습 결과가 달라 저장하지 않았습니다.");
                        return;
                    }
                    enterStep(STEP_DONE, nowMs);
                    return;
                }
            }
        }
        if ((nowMs - stepStartMs) >= STEP_TIMEOUT_MS) {
            fail(timeoutMessage(step));
        }
    }

    @Override
    public synchronized void onRecord(int fn, byte[] buf, int off, int len, long tMs) {
        if (!isActive() || buf == null || off < 0 || len <= 0 || off + len > buf.length) {
            return;
        }
        fn &= 0xFF;
        if (step == STEP_GEAR_P) {
            observeGearP(fn, buf, off, len);
            observeWhlP(fn, buf, off, len);
            if ((tMs - stepStartMs) >= GEAR_P_HOLD_MS && gearPFrames >= 5) {
                enterStep(STEP_GEAR_R, tMs);
            }
        } else if (step == STEP_GEAR_R) {
            observeGearR(fn, buf, off, len, tMs);
        } else if (step == STEP_GEAR_N) {
            observeGearN(fn, buf, off, len, tMs);
        } else if (step == STEP_GEAR_D) {
            observeGearD(fn, buf, off, len, tMs);
        } else if (step == STEP_GEAR_P2) {
            observeGearP2(fn, buf, off, len, tMs);
        } else if (step == STEP_SAS_CENTER) {
            observeSasCenter(fn, buf, off, len);
        } else if (step == STEP_SAS_LEFT) {
            observeSasTurn(fn, buf, off, len, true, tMs);
        } else if (step == STEP_SAS_RIGHT) {
            observeSasTurn(fn, buf, off, len, false, tMs);
        } else if (step == STEP_WHL_DRIVE) {
            observeWhlMove(fn, buf, off, len, false, tMs);
        } else if (step == STEP_WHL_REV) {
            observeWhlMove(fn, buf, off, len, true, tMs);
        }
    }

    private void enterStep(int next, long tMs) {
        this.step = next;
        this.stepStartMs = tMs;
        if (next == STEP_GEAR_R) {
            this.reverseSeenInR = false;
            this.rHoldStartMs = reverseActive && expected == null ? tMs : -1L;
            if (reverseActive) this.reverseSeenInR = true;
        } else if (next == STEP_SAS_LEFT) {
            for (int i = 0; i < MAX_FN; i++) {
                sHasPrev[i] = false;
                sLeftHoldStartMs[i] = -1L;
                sLeftPeak[i] = 0.0;
            }
        } else if (next == STEP_SAS_RIGHT) {
            for (int i = 0; i < MAX_FN; i++) {
                sRightHoldStartMs[i] = -1L;
                sRightPeak[i] = 0.0;
            }
        } else if (next == STEP_WHL_DRIVE) {
            for (int i = 0; i < MAX_FN; i++) {
                wEligible[i] = wSeenInP[i] && wParkMax[i] < WHL_PARK_MAX_KPH;
                wMoveStreak[i] = 0;
                wDriveMoved[i] = false;
                wRevMoved[i] = false;
                wMoveOkCount[i] = 0;
                wChanges[i] = 0;
                wHasSig[i] = false;
                wStopStartMs[i] = -1L;
            }
        }
    }

    private void fail(String reason) {
        this.step = STEP_FAILED;
        this.failReason = reason;
    }

    private static int slotIdx(int fn, int b, int shift) {
        return (fn * MAX_GEAR_BYTES + b) * NUM_SHIFTS + shift;
    }

    private void observeGearP(int fn, byte[] buf, int off, int len) {
        if (len < 2) return;
        if (expected != null && (fn != expected.fnGear || len < expected.gearMinLen)) return;
        gearPFrames++;
        int lim = Math.min(len, MAX_GEAR_BYTES);
        if (gLen[fn] < len) {
            gLen[fn] = (byte) Math.min(len, 127);
        }
        for (int b = 0; b < lim; b++) {
            int bv = buf[off + b] & 0xFF;
            for (int sh = 0; sh < NUM_SHIFTS; sh++) {
                int v = (bv >> sh) & 0x0F;
                int si = slotIdx(fn, b, sh);
                if (expected != null && (b != expected.gearByteIndex || sh != expected.gearBitShift
                        || v != expected.gearValP)) {
                    gState[si] = 2;
                    continue;
                }
                if (gState[si] == 0) {
                    gState[si] = 1;
                    gPVal[si] = (byte) v;
                } else if (gState[si] == 1 && (gPVal[si] & 0xFF) != v) {
                    gState[si] = 2;
                }
            }
        }
    }

    private void observeGearR(int fn, byte[] buf, int off, int len, long tMs) {
        if (len < 2) return;
        if (expected != null && fn != expected.fnGear) return;
        int lim = Math.min(len, MAX_GEAR_BYTES);
        boolean anyChanged = false;
        for (int b = 0; b < lim; b++) {
            int bv = buf[off + b] & 0xFF;
            for (int sh = 0; sh < NUM_SHIFTS; sh++) {
                int si = slotIdx(fn, b, sh);
                byte st = gState[si];
                if (st != 1 && st != 3) continue;
                int v = (bv >> sh) & 0x0F;
                int pv = gPVal[si] & 0xFF;
                if (v != pv && (expected == null || v == expected.gearValR)) {
                    if (st == 1 || (gRVal[si] & 0xFF) != v) {
                        gState[si] = 3;
                        gRVal[si] = (byte) v;
                        gChangeMs[si] = tMs;
                    }
                    anyChanged = true;
                } else if (st == 3) {
                    // Returned to P value during R phase; keep listening in case user was mid-shift
                    gState[si] = 1;
                    gChangeMs[si] = -1L;
                }
            }
        }
        if (expected != null && !anyChanged) rHoldStartMs = -1L;
        if (anyChanged && rHoldStartMs < 0L) {
            rHoldStartMs = tMs;
        }
    }

    private int finalizeGearR() {
        int count = 0;
        for (int si = 0; si < GEAR_SLOTS; si++) {
            if (gState[si] == 3) {
                count++;
                gChangeMs[si] = -1L;
            } else {
                gState[si] = 2;
            }
        }
        return count;
    }

    private void observeGearN(int fn, byte[] buf, int off, int len, long tMs) {
        if (len < 2) return;
        int lim = Math.min(len, MAX_GEAR_BYTES);
        for (int b = 0; b < lim; b++) {
            int bv = buf[off + b] & 0xFF;
            for (int sh = 0; sh < NUM_SHIFTS; sh++) {
                int si = slotIdx(fn, b, sh);
                byte st = gState[si];
                if (st != 3 && st != 4) continue;
                int v = (bv >> sh) & 0x0F;
                int pv = gPVal[si] & 0xFF;
                int rv = gRVal[si] & 0xFF;
                if (v != pv && v != rv && (expected == null || v == expected.gearValN)) {
                    if (st == 3 || (gNVal[si] & 0xFF) != v) {
                        gState[si] = 4;
                        gNVal[si] = (byte) v;
                        gChangeMs[si] = tMs;
                    }
                } else if (st == 4) {
                    gState[si] = 3;
                    gChangeMs[si] = -1L;
                }
            }
        }
    }

    private void observeGearD(int fn, byte[] buf, int off, int len, long tMs) {
        if (len < 2) return;
        int lim = Math.min(len, MAX_GEAR_BYTES);
        for (int b = 0; b < lim; b++) {
            int bv = buf[off + b] & 0xFF;
            for (int sh = 0; sh < NUM_SHIFTS; sh++) {
                int si = slotIdx(fn, b, sh);
                byte st = gState[si];
                if (st != 4 && st != 5) continue;
                int v = (bv >> sh) & 0x0F;
                int pv = gPVal[si] & 0xFF;
                int rv = gRVal[si] & 0xFF;
                int nv = gNVal[si] & 0xFF;
                if (v != pv && v != rv && v != nv && (expected == null || v == expected.gearValD)) {
                    if (st == 4 || (gDVal[si] & 0xFF) != v) {
                        gState[si] = 5;
                        gDVal[si] = (byte) v;
                        gChangeMs[si] = tMs;
                    }
                } else if (st == 5) {
                    gState[si] = 4;
                    gChangeMs[si] = -1L;
                }
            }
        }
    }

    private int checkGearNDReady(int targetState, long nowMs, long holdMs) {
        int ready = 0;
        for (int si = 0; si < GEAR_SLOTS; si++) {
            if (gState[si] == targetState && gChangeMs[si] >= 0L && (nowMs - gChangeMs[si]) >= holdMs) {
                ready++;
            }
        }
        if (ready == 0) {
            return 0;
        }
        for (int si = 0; si < GEAR_SLOTS; si++) {
            if (gState[si] == targetState && gChangeMs[si] >= 0L && (nowMs - gChangeMs[si]) >= holdMs) {
                gChangeMs[si] = -1L;
            } else {
                gState[si] = 2;
            }
        }
        return ready;
    }

    private void observeGearP2(int fn, byte[] buf, int off, int len, long tMs) {
        if (len < 2) return;
        int lim = Math.min(len, MAX_GEAR_BYTES);
        for (int b = 0; b < lim; b++) {
            int bv = buf[off + b] & 0xFF;
            for (int sh = 0; sh < NUM_SHIFTS; sh++) {
                int si = slotIdx(fn, b, sh);
                byte st = gState[si];
                if (st != 5 && st != 6) continue;
                int v = (bv >> sh) & 0x0F;
                int pv = gPVal[si] & 0xFF;
                if (v == pv) {
                    if (st == 5) {
                        gState[si] = 6;
                        gChangeMs[si] = tMs;
                    }
                } else if (st == 6) {
                    gState[si] = 5;
                    gChangeMs[si] = -1L;
                }
            }
        }
    }

    private boolean checkGearP2Ready(long nowMs) {
        int bestIdx = -1;
        int bestScore = Integer.MIN_VALUE;
        for (int si = 0; si < GEAR_SLOTS; si++) {
            if (gState[si] != 6 || gChangeMs[si] < 0L || (nowMs - gChangeMs[si]) < GEAR_P2_HOLD_MS) {
                continue;
            }
            int fn = si / (MAX_GEAR_BYTES * NUM_SHIFTS);
            int rem = si % (MAX_GEAR_BYTES * NUM_SHIFTS);
            int b = rem / NUM_SHIFTS;
            int sh = rem % NUM_SHIFTS;
            int pv = gPVal[si] & 0xFF;
            int rv = gRVal[si] & 0xFF;
            int nv = gNVal[si] & 0xFF;
            int dv = gDVal[si] & 0xFF;
            int score = 0;
            if ((fn == 0x21 && b == 1 && sh == 3) || (fn == 0x5E && b == 1 && sh == 0)) {
                score += 60;
            }
            if (sh == 0 || sh == 4) {
                score += 20;
            }
            if ((gLen[fn] & 0xFF) == 8) {
                score += 10;
            }
            if (pv == 0 && rv == 7 && nv == 6 && dv == 5) {
                score += 10;
            }
            score -= b;
            if (score > bestScore) {
                bestScore = score;
                bestIdx = si;
            }
        }
        if (bestIdx < 0) {
            return false;
        }
        resFnGear = bestIdx / (MAX_GEAR_BYTES * NUM_SHIFTS);
        int rem = bestIdx % (MAX_GEAR_BYTES * NUM_SHIFTS);
        resGearByte = rem / NUM_SHIFTS;
        resGearShift = rem % NUM_SHIFTS;
        resGearMinLen = resGearByte + 1;
        resGearP = gPVal[bestIdx] & 0xFF;
        resGearR = gRVal[bestIdx] & 0xFF;
        resGearN = gNVal[bestIdx] & 0xFF;
        resGearD = gDVal[bestIdx] & 0xFF;
        return true;
    }

    private void observeWhlP(int fn, byte[] buf, int off, int len) {
        if (expected != null && fn != expected.fnWhlSpd11) return;
        if (len != 8) return;
        wSeenInP[fn] = true;
        double mx = 0.0;
        for (int k = 0; k < 8; k += 2) {
            double v = decodeWhl(buf, off + k);
            if (v > mx) mx = v;
        }
        if (mx > wParkMax[fn]) {
            wParkMax[fn] = mx;
        }
    }

    private void observeSasCenter(int fn, byte[] buf, int off, int len) {
        if (expected != null && fn != expected.fnSas11) return;
        if (len < 5) return;
        sasCenterFrames++;
        double deg = decodeSasDeg(buf, off);
        sSeen[fn] = true;
        sCenterCount[fn]++;
        if (deg < sCMin[fn]) sCMin[fn] = deg;
        if (deg > sCMax[fn]) sCMax[fn] = deg;
        sCBase[fn] = deg;
        if ((buf[off + 3] & 0xFF) == 0x07) {
            sHasB307[fn] = true;
        }
    }

    private int finalizeSasCenter() {
        int alive = 0;
        for (int fn = 0; fn < MAX_FN; fn++) {
            if (sSeen[fn] && sCenterCount[fn] >= 3
                    && (sCMax[fn] - sCMin[fn]) <= SAS_CENTER_MAX_SPREAD_DEG
                    && Math.abs(sCBase[fn]) <= SAS_CENTER_MAX_ABS_DEG) {
                sAlive[fn] = true;
                alive++;
            }
        }
        return alive;
    }

    private void observeSasTurn(int fn, byte[] buf, int off, int len, boolean isLeft, long tMs) {
        if (len < 5 || !sAlive[fn]) return;
        double deg = decodeSasDeg(buf, off);
        if ((buf[off + 3] & 0xFF) == 0x07) {
            sHasB307[fn] = true;
        }
        if (sHasPrev[fn] && Math.abs(deg - sPrevDeg[fn]) > SAS_MAX_STEP_JUMP_DEG) {
            sJumpFails[fn]++;
        }
        sPrevDeg[fn] = deg;
        sHasPrev[fn] = true;
        double delta = deg - sCBase[fn];
        double absDelta = Math.abs(delta);
        if (isLeft) {
            if (absDelta >= SAS_MIN_EXCURSION_DEG && absDelta <= SAS_MAX_EXCURSION_DEG) {
                if (sLeftHoldStartMs[fn] < 0L) {
                    sLeftHoldStartMs[fn] = tMs;
                }
                if (absDelta > Math.abs(sLeftPeak[fn])) {
                    sLeftPeak[fn] = delta;
                }
            } else if (absDelta < SAS_MIN_EXCURSION_DEG * 0.7) {
                sLeftHoldStartMs[fn] = -1L;
            }
        } else {
            double left = sLeftPeak[fn];
            if (Math.abs(left) < SAS_MIN_EXCURSION_DEG) return;
            if ((delta * left) < 0.0
                    && absDelta >= SAS_MIN_EXCURSION_DEG && absDelta <= SAS_MAX_EXCURSION_DEG) {
                if (sRightHoldStartMs[fn] < 0L) {
                    sRightHoldStartMs[fn] = tMs;
                }
                if (absDelta > Math.abs(sRightPeak[fn])) {
                    sRightPeak[fn] = delta;
                }
            } else if (absDelta < SAS_MIN_EXCURSION_DEG * 0.7) {
                sRightHoldStartMs[fn] = -1L;
            }
        }
    }

    private boolean checkSasTurnReady(boolean isLeft, long nowMs) {
        boolean anyB307Ready = false;
        boolean anyNonB307Ready = false;
        for (int fn = 0; fn < MAX_FN; fn++) {
            if (!sAlive[fn]) continue;
            long st = isLeft ? sLeftHoldStartMs[fn] : sRightHoldStartMs[fn];
            double pk = isLeft ? sLeftPeak[fn] : sRightPeak[fn];
            if (st >= 0L && Math.abs(pk) >= SAS_MIN_EXCURSION_DEG) {
                long held = nowMs - st;
                if (sHasB307[fn] && held >= SAS_TURN_HOLD_MS) {
                    anyB307Ready = true;
                } else if (held >= SAS_NON_B307_GRACE_MS) {
                    anyNonB307Ready = true;
                }
            }
        }
        return anyB307Ready || anyNonB307Ready;
    }

    private boolean finalizeSasRight() {
        int bestFn = -1;
        int bestScore = Integer.MIN_VALUE;
        for (int fn = 0; fn < MAX_FN; fn++) {
            if (!sAlive[fn]) continue;
            double l = sLeftPeak[fn];
            double r = sRightPeak[fn];
            if (Math.abs(l) < SAS_MIN_EXCURSION_DEG || Math.abs(r) < SAS_MIN_EXCURSION_DEG) continue;
            if ((l * r) >= 0.0) continue;
            int score = (sHasB307[fn] ? 100 : 0)
                    + ((fn == 0x46 || fn == 0x53) ? 15 : 0)
                    + (int) (Math.min(Math.abs(l), Math.abs(r)) / 10.0)
                    - (sJumpFails[fn] * 20);
            if (score > bestScore) {
                bestScore = score;
                bestFn = fn;
            }
        }
        if (bestFn < 0) {
            return false;
        }
        resFnSas = bestFn;
        resSasSign = (sLeftPeak[bestFn] > 0.0) ? 1 : -1;
        return true;
    }

    private void observeWhlMove(int fn, byte[] buf, int off, int len, boolean isRev, long tMs) {
        if (len != 8 || !wEligible[fn]) return;
        if (isRev && !wDriveMoved[fn]) return;
        long sig = packSig64(buf, off, len);
        if (wHasSig[fn] && wLastSig[fn] != sig) {
            wChanges[fn]++;
        }
        wLastSig[fn] = sig;
        wHasSig[fn] = true;

        tmpSnap.whlFl = decodeWhl(buf, off);
        tmpSnap.whlFr = decodeWhl(buf, off + 2);
        tmpSnap.whlRl = decodeWhl(buf, off + 4);
        tmpSnap.whlRr = decodeWhl(buf, off + 6);
        if (!OdometryTracker.isWheelSamplePlausible(tmpSnap)) {
            wMoveStreak[fn] = 0;
            wStopStartMs[fn] = -1L;
            return;
        }
        double avg = 0.25 * (tmpSnap.whlFl + tmpSnap.whlFr + tmpSnap.whlRl + tmpSnap.whlRr);
        if (avg >= WHL_MOVE_MIN_KPH && avg <= WHL_MOVE_MAX_KPH) {
            wMoveStreak[fn]++;
            wMoveOkCount[fn]++;
            wStopStartMs[fn] = -1L;
            if (wMoveStreak[fn] >= WHL_MIN_MOVE_FRAMES) {
                if (isRev) {
                    wRevMoved[fn] = true;
                } else {
                    wDriveMoved[fn] = true;
                }
            }
        } else if (avg < WHL_PARK_MAX_KPH) {
            wMoveStreak[fn] = 0;
            boolean moved = isRev ? wRevMoved[fn] : wDriveMoved[fn];
            if (moved && wStopStartMs[fn] < 0L) {
                wStopStartMs[fn] = tMs;
            }
        } else {
            wMoveStreak[fn] = 0;
        }
    }

    private boolean checkWhlStopReady(boolean isRev, long nowMs) {
        for (int fn = 0; fn < MAX_FN; fn++) {
            boolean moved = isRev ? wRevMoved[fn] : wDriveMoved[fn];
            if (moved && wStopStartMs[fn] >= 0L && (nowMs - wStopStartMs[fn]) >= WHL_STOP_HOLD_MS) {
                return true;
            }
        }
        return false;
    }

    private boolean finalizeWhl(long nowMs) {
        int bestFn = -1;
        int bestScore = Integer.MIN_VALUE;
        for (int fn = 0; fn < MAX_FN; fn++) {
            if (!wDriveMoved[fn] || !wRevMoved[fn]) continue;
            int score = 100
                    + ((fn == 0x29 || fn == 0x6E) ? 20 : 0)
                    + Math.min(wChanges[fn], 40)
                    + Math.min(wMoveOkCount[fn], 60);
            if (score > bestScore) {
                bestScore = score;
                bestFn = fn;
            }
        }
        if (bestFn < 0) {
            return false;
        }
        resFnWhl = bestFn;
        learnedAtMs = nowMs;
        return true;
    }

    public synchronized VehicleProfile buildLearnedProfile(VehicleProfile geomBase) {
        if (step != STEP_DONE || resFnWhl < 0 || resFnSas < 0 || resFnGear < 0) {
            return null;
        }
        VehicleProfile base = (geomBase != null) ? geomBase : VehicleProfile.NIRO_EV;
        return base.withCanMap(
                "learned",
                String.format(Locale.US, "Learned CAN (WHL 0x%02X / SAS 0x%02X / GEAR 0x%02X)",
                        resFnWhl, resFnSas, resFnGear),
                resFnWhl,
                resFnSas,
                resFnGear,
                resGearMinLen,
                resGearByte,
                resGearShift,
                resGearP,
                resGearR,
                resGearN,
                resGearD,
                resSasSign,
                true);
    }

    public synchronized CanProfileStore.StoredCanProfile toStoredProfile(long wallTimeMs) {
        if (step != STEP_DONE || resFnWhl < 0 || resFnSas < 0 || resFnGear < 0) {
            return null;
        }
        return new CanProfileStore.StoredCanProfile(
                "learned",
                "learned",
                resFnWhl,
                resFnSas,
                resFnGear,
                resGearMinLen,
                resGearByte,
                resGearShift,
                resGearP,
                resGearR,
                resGearN,
                resGearD,
                resSasSign,
                wallTimeMs > 0L ? wallTimeMs : learnedAtMs);
    }

    public synchronized String statusKeyValue() {
        String stateStr;
        if (step == STEP_IDLE) stateStr = "IDLE";
        else if (step == STEP_DONE) stateStr = "DONE";
        else if (step == STEP_FAILED) stateStr = "FAILED";
        else stateStr = "RUNNING";

        int idx = (step >= STEP_GEAR_P && step <= STEP_WHL_REV) ? step : (step == STEP_DONE ? TOTAL_STEPS : 0);
        String msg = stepPrompt(step, failReason);
        StringBuilder sb = new StringBuilder(256);
        sb.append("state=").append(stateStr).append('\n');
        sb.append("step=").append(step).append('\n');
        sb.append("progress=").append(idx).append('/').append(TOTAL_STEPS).append('\n');
        sb.append("message=").append(msg.replace('\n', ' ')).append('\n');
        sb.append(String.format(Locale.US, "gear=%s\n",
                resFnGear >= 0
                        ? String.format(Locale.US, "0x%02X(b%d>>%d P=%d R=%d N=%d D=%d)",
                                resFnGear, resGearByte, resGearShift, resGearP, resGearR, resGearN, resGearD)
                        : "pending"));
        sb.append(String.format(Locale.US, "sas=%s\n",
                resFnSas >= 0 ? String.format(Locale.US, "0x%02X(sign=%+d)", resFnSas, resSasSign) : "pending"));
        sb.append(String.format(Locale.US, "whl=%s\n",
                resFnWhl >= 0 ? String.format(Locale.US, "0x%02X", resFnWhl) : "pending"));
        return sb.toString();
    }

    public synchronized String bannerText() {
        if (step == STEP_DONE) {
            return String.format(Locale.US, "CAN 학습 완료 · WHL 0x%02X / SAS 0x%02X / GEAR 0x%02X",
                    resFnWhl, resFnSas, resFnGear);
        }
        if (step == STEP_FAILED) {
            return "CAN 학습 중단 · " + failReason;
        }
        if (step >= STEP_GEAR_P && step <= STEP_WHL_REV) {
            return String.format(Locale.US, "[%d/%d] %s", step, TOTAL_STEPS, stepPrompt(step, ""));
        }
        return "";
    }

    public static String stepPrompt(int s, String failMsg) {
        switch (s) {
            case STEP_GEAR_P: return "정차 상태에서 기어를 P에 두세요 (기준 수집 중)";
            case STEP_GEAR_R: return "브레이크를 밟고 기어를 R로 바꾸세요";
            case STEP_GEAR_N: return "기어를 N으로 바꾸고 잠시 유지하세요";
            case STEP_GEAR_D: return "기어를 D로 바꾸고 잠시 유지하세요";
            case STEP_GEAR_P2: return "기어를 다시 P로 되돌리세요";
            case STEP_SAS_CENTER: return "핸들을 정중앙(0°)에 맞추고 유지하세요";
            case STEP_SAS_LEFT: return "핸들을 왼쪽으로 반 바퀴 이상 돌려 유지하세요";
            case STEP_SAS_RIGHT: return "핸들을 오른쪽으로 반 바퀴 이상 돌려 유지하세요";
            case STEP_WHL_DRIVE: return "안전한 평지에서 천천히 전진(2~3m) 후 정지하세요";
            case STEP_WHL_REV: return "천천히 후진(2~3m) 후 정지하세요";
            case STEP_DONE: return "CAN 신호 학습 및 저장 완료!";
            case STEP_FAILED: return (failMsg != null && failMsg.length() > 0) ? failMsg : "CAN 학습 실패";
            default: return "대기 중";
        }
    }

    private static String timeoutMessage(int s) {
        switch (s) {
            case STEP_GEAR_P: return "기어 P 기준 프레임이 부족합니다.";
            case STEP_GEAR_R: return "기어 R 변경 신호를 감지하지 못했습니다.";
            case STEP_GEAR_N: return "기어 N 변경 신호를 감지하지 못했습니다.";
            case STEP_GEAR_D: return "기어 D 변경 신호를 감지하지 못했습니다.";
            case STEP_GEAR_P2: return "기어 P 복귀 신호를 찾지 못했습니다.";
            case STEP_SAS_CENTER: return "핸들 정중앙 신호를 찾지 못했습니다.";
            case STEP_SAS_LEFT: return "핸들 좌회전(90° 이상)을 감지하지 못했습니다.";
            case STEP_SAS_RIGHT: return "핸들 우회전(90° 이상)을 감지하지 못했습니다.";
            case STEP_WHL_DRIVE: return "전진 휠속도(1.5 km/h 이상) 후 정지를 감지하지 못했습니다.";
            case STEP_WHL_REV: return "후진 휠속도(1.5 km/h 이상) 후 정지를 감지하지 못했습니다.";
            default: return "학습 시간이 초과되었습니다.";
        }
    }

    private static double decodeWhl(byte[] buf, int idx) {
        int raw = ((buf[idx] & 0xFF) | ((buf[idx + 1] & 0xFF) << 8)) & 0x3FFF;
        return raw * 0.03125;
    }

    private static double decodeSasDeg(byte[] buf, int off) {
        int raw = (buf[off] & 0xFF) | ((buf[off + 1] & 0xFF) << 8);
        if ((raw & 0x8000) != 0) raw -= 0x10000;
        return raw * 0.1;
    }

    private static long packSig64(byte[] buf, int off, int len) {
        long sig = 0L;
        int lim = Math.min(len, 8);
        for (int i = 0; i < lim; i++) {
            sig = (sig << 8) | (buf[off + i] & 0xFFL);
        }
        return sig;
    }
}
