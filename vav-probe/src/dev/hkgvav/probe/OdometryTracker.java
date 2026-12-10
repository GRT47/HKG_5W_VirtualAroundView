package dev.hkgvav.probe;

/**
 * Thread-safe real-time Ackermann dead-reckoning tracker with physical EV trough-reversal
 * direction logic and 64-entry interpolation ring buffer. Pure Java (host-testable).
 */
public final class OdometryTracker {
    private static final int RING_CAP = 64;
    public static final double MAX_PLAUSIBLE_WHEEL_KPH = 260.0;
    public static final int CAN_INCOMPAT_THRESHOLD = 3;

    public static final class Pose {
        public long tMs;
        public double x;
        public double y;
        public double psi;
        public double sasDeg;
        public int gear = -1;
        public double speedKph;
        public double cumDistM;
        public boolean directionUncertain;
        public int reversalCount;
        public boolean canIncompatible;

        public void setFrom(Pose other) {
            this.tMs = other.tMs;
            this.x = other.x;
            this.y = other.y;
            this.psi = other.psi;
            this.sasDeg = other.sasDeg;
            this.gear = other.gear;
            this.speedKph = other.speedKph;
            this.cumDistM = other.cumDistM;
            this.directionUncertain = other.directionUncertain;
            this.reversalCount = other.reversalCount;
            this.canIncompatible = other.canIncompatible;
        }
    }

    /**
     * Validates that WHL_SPD11 wheel speeds look physically plausible (protects odometry and
     * auto-calibration when running on another HKMC vehicle with a different hscan_mux fn table).
     */
    public static boolean isWheelSamplePlausible(CanSignals.Snapshot snap) {
        if (snap == null) {
            return false;
        }
        double rl = snap.whlRl;
        double rr = snap.whlRr;
        if (Double.isNaN(rl) || Double.isInfinite(rl) || rl < 0.0 || rl > MAX_PLAUSIBLE_WHEEL_KPH
                || Double.isNaN(rr) || Double.isInfinite(rr) || rr < 0.0 || rr > MAX_PLAUSIBLE_WHEEL_KPH) {
            return false;
        }
        if (Math.abs(rl - rr) > Math.max(15.0, 0.40 * Math.max(rl, rr))) {
            return false;
        }
        double fl = snap.whlFl;
        double fr = snap.whlFr;
        if (!Double.isNaN(fl) && !Double.isNaN(fr)) {
            if (Double.isInfinite(fl) || fl < 0.0 || fl > MAX_PLAUSIBLE_WHEEL_KPH
                    || Double.isInfinite(fr) || fr < 0.0 || fr > MAX_PLAUSIBLE_WHEEL_KPH) {
                return false;
            }
            if (Math.abs(fl - fr) > Math.max(20.0, 0.45 * Math.max(fl, fr))) {
                return false;
            }
            double vFront = 0.5 * (fl + fr);
            double vRear = 0.5 * (rl + rr);
            if (Math.abs(vFront - vRear) > Math.max(25.0, 0.45 * Math.max(vFront, vRear))) {
                return false;
            }
        }
        return true;
    }

    private final Pose[] ring = new Pose[RING_CAP];
    private int count;
    private int writeIdx;

    private boolean initialized;
    private int curSign = -1;
    private boolean hasPrevWhl;
    private double prevVKph;
    private long prevWhlMs;
    private int pendingDes;
    private long pendingStartMs;
    private double pendingMinVKph;
    private long pendingLowSinceMs = -1L;
    private boolean pendingDecelSeen;
    private int reversalCount;
    private boolean inAbsTail;

    private int latestGear = -1;
    private double latestSasDeg;

    private VehicleProfile vehicleProfile = VehicleProfile.NIRO_EV;
    private double steerRatio = VavCalibration.STEER_RATIO;
    private double sasOffsetDeg = 0.0;
    private static final double MIN_MOTION_KPH = 0.20;
    private static final double ABS_TAIL_MAX_KPH = 0.75;
    private static final double ABS_TAIL_STEP_MAX_M = 0.085;
    private double wheelDiffMaxWeight = 0.45;

    private double x;
    private double y;
    private double psi;
    private double cumDistM;

    private int consecutiveInvalidWhl;
    private int consecutiveValidWhl;
    private int totalInvalidWhl;
    private int totalValidWhl;
    private boolean canIncompatible;

    public OdometryTracker() {
        for (int i = 0; i < RING_CAP; i++) {
            ring[i] = new Pose();
        }
    }

    public synchronized void setVehicleProfile(VehicleProfile p) {
        if (p != null) {
            this.vehicleProfile = p;
            this.steerRatio = Math.max(10.5, Math.min(17.5, p.defaultSteerRatio));
        }
    }

    public synchronized VehicleProfile vehicleProfile() {
        return vehicleProfile;
    }

    public synchronized void configure(double steerRatio, double sasOffsetDeg, double wheelDiffMaxWeight) {
        if (!Double.isNaN(steerRatio)) {
            this.steerRatio = Math.max(10.5, Math.min(17.5, steerRatio));
        }
        if (!Double.isNaN(sasOffsetDeg)) {
            this.sasOffsetDeg = Math.max(-8.0, Math.min(8.0, sasOffsetDeg));
        }
        if (!Double.isNaN(wheelDiffMaxWeight)) {
            this.wheelDiffMaxWeight = Math.max(0.0, Math.min(0.85, wheelDiffMaxWeight));
        }
    }

    public synchronized double steerRatio() {
        return steerRatio;
    }

    public synchronized double sasOffsetDeg() {
        return sasOffsetDeg;
    }

    public synchronized double wheelDiffMaxWeight() {
        return wheelDiffMaxWeight;
    }

    public synchronized boolean isCanIncompatible() {
        return canIncompatible;
    }

    public synchronized int invalidWhlCount() {
        return totalInvalidWhl;
    }

    public synchronized int validWhlCount() {
        return totalValidWhl;
    }

    public synchronized void reset() {
        count = 0;
        writeIdx = 0;
        initialized = false;
        curSign = -1;
        hasPrevWhl = false;
        prevVKph = 0.0;
        prevWhlMs = 0L;
        pendingDes = 0;
        pendingStartMs = 0L;
        pendingMinVKph = 0.0;
        pendingLowSinceMs = -1L;
        pendingDecelSeen = false;
        reversalCount = 0;
        inAbsTail = false;
        latestGear = -1;
        latestSasDeg = 0.0;
        x = 0.0;
        y = 0.0;
        psi = 0.0;
        cumDistM = 0.0;
        consecutiveInvalidWhl = 0;
        consecutiveValidWhl = 0;
        totalInvalidWhl = 0;
        totalValidWhl = 0;
        canIncompatible = false;
    }

    public synchronized void onTelemetry(int fn, CanSignals.Snapshot snap, long tMs) {
        if (snap == null) return;
        if (snap.gear >= 0) {
            latestGear = snap.gear;
        }
        if (!Double.isNaN(snap.sasDeg)) {
            latestSasDeg = snap.sasDeg;
        }

        if (fn != CanSignals.FN_WHL_SPD11) {
            return;
        }
        if (!isWheelSamplePlausible(snap)) {
            totalInvalidWhl++;
            consecutiveInvalidWhl++;
            consecutiveValidWhl = 0;
            if (consecutiveInvalidWhl >= CAN_INCOMPAT_THRESHOLD) {
                canIncompatible = true;
            }
            hasPrevWhl = false;
            inAbsTail = false;

            Pose slot = ring[writeIdx];
            slot.tMs = tMs;
            slot.x = x;
            slot.y = y;
            slot.psi = psi;
            slot.sasDeg = latestSasDeg;
            slot.gear = latestGear;
            slot.speedKph = 0.0;
            slot.cumDistM = cumDistM;
            slot.directionUncertain = false;
            slot.reversalCount = reversalCount;
            slot.canIncompatible = canIncompatible;
            writeIdx = (writeIdx + 1) % RING_CAP;
            if (count < RING_CAP) {
                count++;
            }
            return;
        }
        totalValidWhl++;
        consecutiveValidWhl++;
        consecutiveInvalidWhl = 0;
        if (canIncompatible && consecutiveValidWhl >= CAN_INCOMPAT_THRESHOLD) {
            canIncompatible = false;
        }

        double vKph = 0.5 * (snap.whlRl + snap.whlRr);
        int des = (latestGear == 5) ? 1 : ((latestGear == 7) ? -1 : 0);

        if (!initialized) {
            curSign = (latestGear == 5) ? 1 : -1;
            initialized = true;
        }

        int stepSign;
        boolean uncertain = false;
        if (des == 0) {
            stepSign = (vKph > 0.10) ? curSign : 0;
            pendingDes = 0;
            pendingLowSinceMs = -1L;
            pendingDecelSeen = false;
        } else if (des == curSign) {
            stepSign = curSign;
            pendingDes = 0;
            pendingLowSinceMs = -1L;
            pendingDecelSeen = false;
        } else {
            uncertain = true;
            // Shifting D<->R while rolling: wait until stop, speed-trough rebound (any trough),
            // low-speed reversal plateau, or hard safety timeout before flipping direction.
            if (pendingDes != des) {
                pendingDes = des;
                pendingStartMs = tMs;
                pendingMinVKph = vKph;
                pendingDecelSeen = false;
                pendingLowSinceMs = (vKph <= 0.35) ? tMs : -1L;
            } else {
                if (vKph < pendingMinVKph - 0.01) {
                    pendingMinVKph = vKph;
                    pendingDecelSeen = true;
                }
                if (vKph <= 0.35) {
                    if (pendingLowSinceMs < 0L) {
                        pendingLowSinceMs = tMs;
                    }
                } else {
                    pendingLowSinceMs = -1L;
                }
            }
            long elapsedMs = Math.max(0L, tMs - pendingStartMs);
            long lowDurMs = (pendingLowSinceMs >= 0L) ? Math.max(0L, tMs - pendingLowSinceMs) : 0L;
            boolean rebound = (vKph >= pendingMinVKph + 0.08)
                    && (pendingDecelSeen || elapsedMs >= 200L || pendingMinVKph <= 0.60);
            if (vKph <= 0.18 || rebound || lowDurMs >= 220L || elapsedMs >= 1800L) {
                curSign = des;
                pendingDes = 0;
                pendingLowSinceMs = -1L;
                pendingDecelSeen = false;
                reversalCount++;
                uncertain = false;
                inAbsTail = false;
            }
            stepSign = curSign;
        }

        if (hasPrevWhl) {
            double dtSec = (tMs - prevWhlMs) / 1000.0;
            if (dtSec > 0.0 && dtSec < 0.5) {
                if (vKph > prevVKph + 0.05) {
                    inAbsTail = false;
                } else if (dtSec > 0.01 && vKph < ABS_TAIL_MAX_KPH) {
                    double v0Mps = prevVKph / 3.6;
                    double v1Mps = vKph / 3.6;
                    if (v1Mps > 0.01 && v0Mps > v1Mps) {
                        double dinv = (1.0 / v1Mps) - (1.0 / v0Mps);
                        if (dinv > 1e-4 && (dtSec / dinv) < ABS_TAIL_STEP_MAX_M) {
                            inAbsTail = true;
                        }
                    }
                }
                double vEffKph = (vKph < MIN_MOTION_KPH || inAbsTail) ? 0.0 : vKph;
                double vMps = stepSign * vEffKph / 3.6;
                double effSas = latestSasDeg - sasOffsetDeg;
                double delta = Math.toRadians(effSas / steerRatio);
                double omegaSas = (vMps / vehicleProfile.wheelbaseM) * Math.tan(delta);
                double omega = omegaSas;
                if (wheelDiffMaxWeight > 0.0 && vEffKph >= 1.2 && Math.abs(omegaSas) >= 0.04) {
                    double omegaWhl = stepSign * ((snap.whlRr - snap.whlRl) / 3.6) / vehicleProfile.effectiveRearTrackM;
                    if (omegaWhl * omegaSas > 0.0
                            && Math.abs(omegaWhl) >= 0.65 * Math.abs(omegaSas)
                            && Math.abs(omegaWhl) <= 1.45 * Math.abs(omegaSas)) {
                        double spdRamp = Math.min(1.0, (vEffKph - 1.2) / 1.3);
                        double wWhl = wheelDiffMaxWeight * spdRamp;
                        omega = (1.0 - wWhl) * omegaSas + wWhl * omegaWhl;
                    }
                }
                double psiMid = psi + 0.5 * omega * dtSec;
                x += vMps * Math.cos(psiMid) * dtSec;
                y += vMps * Math.sin(psiMid) * dtSec;
                psi += omega * dtSec;
                cumDistM += Math.abs(vMps) * dtSec;
            }
        }

        prevVKph = vKph;
        prevWhlMs = tMs;
        hasPrevWhl = true;

        Pose slot = ring[writeIdx];
        slot.tMs = tMs;
        slot.x = x;
        slot.y = y;
        slot.psi = psi;
        slot.sasDeg = latestSasDeg;
        slot.gear = latestGear;
        slot.speedKph = inAbsTail ? 0.0 : vKph;
        slot.cumDistM = cumDistM;
        slot.directionUncertain = uncertain;
        slot.reversalCount = reversalCount;
        slot.canIncompatible = canIncompatible;
        writeIdx = (writeIdx + 1) % RING_CAP;
        if (count < RING_CAP) {
            count++;
        }
    }

    public synchronized boolean poseAt(long targetMs, Pose out) {
        if (out == null) return false;
        if (count == 0) {
            out.tMs = targetMs;
            out.x = 0.0;
            out.y = 0.0;
            out.psi = 0.0;
            out.sasDeg = latestSasDeg;
            out.gear = latestGear;
            out.speedKph = 0.0;
            out.cumDistM = 0.0;
            out.directionUncertain = false;
            out.reversalCount = 0;
            out.canIncompatible = false;
            return false;
        }

        int oldestIdx = (writeIdx - count + RING_CAP) % RING_CAP;
        Pose oldest = ring[oldestIdx];
        if (targetMs <= oldest.tMs || count == 1) {
            out.setFrom(oldest);
            return true;
        }

        int newestIdx = (writeIdx - 1 + RING_CAP) % RING_CAP;
        Pose newest = ring[newestIdx];
        if (targetMs >= newest.tMs) {
            out.setFrom(newest);
            return true;
        }

        Pose prev = oldest;
        for (int i = 1; i < count; i++) {
            Pose cur = ring[(oldestIdx + i) % RING_CAP];
            if (targetMs <= cur.tMs) {
                long span = cur.tMs - prev.tMs;
                double u = span > 0 ? ((double) (targetMs - prev.tMs) / (double) span) : 1.0;
                if (u < 0.0) u = 0.0;
                if (u > 1.0) u = 1.0;
                out.tMs = targetMs;
                out.x = prev.x + (cur.x - prev.x) * u;
                out.y = prev.y + (cur.y - prev.y) * u;
                out.psi = prev.psi + (cur.psi - prev.psi) * u;
                out.sasDeg = prev.sasDeg + (cur.sasDeg - prev.sasDeg) * u;
                out.speedKph = prev.speedKph + (cur.speedKph - prev.speedKph) * u;
                out.cumDistM = prev.cumDistM + (cur.cumDistM - prev.cumDistM) * u;
                out.gear = (u >= 0.5) ? cur.gear : prev.gear;
                out.directionUncertain = prev.directionUncertain || cur.directionUncertain;
                out.reversalCount = (u >= 0.5) ? cur.reversalCount : prev.reversalCount;
                out.canIncompatible = prev.canIncompatible || cur.canIncompatible;
                return true;
            }
            prev = cur;
        }
        out.setFrom(newest);
        return true;
    }

    public synchronized void latest(Pose out) {
        if (out == null) return;
        if (count == 0) {
            poseAt(0L, out);
            return;
        }
        out.setFrom(ring[(writeIdx - 1 + RING_CAP) % RING_CAP]);
    }
}
