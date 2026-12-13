package dev.hkgvav.probe;

import java.util.concurrent.atomic.AtomicInteger;

/**
 * Pure-Java 30fps single-parity frame pacer for interlaced 59.94/60Hz camera sources.
 * Every arrived frame is consumed from SurfaceTexture on GLThread (preventing BufferQueue
 * maxQueue=1 stalls), while only even-parity 30fps timestamps trigger a full render/swap pass.
 */
public final class FramePacer {
    public static final int MAX_DRAIN_PER_DRAW = 16;

    static final long TARGET_PAIR_NS = 33333333L;
    static final long MAX_PAIR_NS = 41000000L;
    static final long MIN_DISPATCH_GAP_NS = 25000000L;
    static final long RESYNC_GAP_NS = 45000000L;

    static final long EVEN_2_MIN_NS = 25000000L;
    static final long EVEN_2_MAX_NS = 42000000L;
    static final long EVEN_4_MIN_NS = 58000000L;
    static final long EVEN_4_MAX_NS = 75000000L;
    static final long WALL_STALL_FALLBACK_NS = 38000000L;

    private final AtomicInteger pendingFrames = new AtomicInteger(0);
    private long expectedSlotNs = -1L;
    private long pairPeriodNs = TARGET_PAIR_NS;
    private long lastRenderedStTsNs = -1L;
    private long lastRenderWallNs = -1L;

    private long pacedSkips;
    private long drainedFrames;
    private long parityResyncs;

    public synchronized void reset() {
        pendingFrames.set(0);
        expectedSlotNs = -1L;
        pairPeriodNs = TARGET_PAIR_NS;
        lastRenderedStTsNs = -1L;
        lastRenderWallNs = -1L;
        pacedSkips = 0L;
        drainedFrames = 0L;
        parityResyncs = 0L;
    }

    public synchronized void anchorTimestamp(long tsNs) {
        if (tsNs > 0L) {
            expectedSlotNs = tsNs;
            lastRenderedStTsNs = tsNs;
        } else {
            expectedSlotNs = -1L;
            lastRenderedStTsNs = -1L;
        }
        pairPeriodNs = TARGET_PAIR_NS;
        lastRenderWallNs = -1L;
    }

    public synchronized void recordDrainOnly() {
        drainedFrames++;
    }

    public int markArrival() {
        return pendingFrames.getAndIncrement();
    }

    public int pendingCount() {
        return pendingFrames.get();
    }

    public int takePending() {
        return pendingFrames.getAndSet(0);
    }

    /**
     * Evaluates a consumed SurfaceTexture hardware timestamp (in ns) and returns true if this
     * frame should be drawn and swapped at the locked 30fps single-parity cadence.
     */
    public synchronized boolean shouldRenderTimestamp(long tsNs) {
        return shouldRenderTimestamp(tsNs, -1L);
    }

    /**
     * Evaluates a consumed SurfaceTexture hardware timestamp (in ns) against optional monotonic
     * wall-clock time so a stale odd field after a GL stall does not trigger a 67~83ms double drop.
     */
    public synchronized boolean shouldRenderTimestamp(long tsNs, long wallNowNs) {
        drainedFrames++;
        if (tsNs <= 0L) {
            if (wallNowNs > 0L) {
                lastRenderWallNs = wallNowNs;
            }
            return true;
        }
        if (expectedSlotNs < 0L) {
            expectedSlotNs = tsNs;
            lastRenderedStTsNs = tsNs;
            if (wallNowNs > 0L) {
                lastRenderWallNs = wallNowNs;
            }
            return true;
        }
        long dt = tsNs - expectedSlotNs;
        if (dt < MIN_DISPATCH_GAP_NS) {
            boolean wallStalled = (wallNowNs > 0L && lastRenderWallNs > 0L
                    && (wallNowNs - lastRenderWallNs) >= WALL_STALL_FALLBACK_NS);
            if (!wallStalled) {
                pacedSkips++;
                return false;
            }
            expectedSlotNs = tsNs;
            pairPeriodNs = TARGET_PAIR_NS;
            parityResyncs++;
            lastRenderedStTsNs = tsNs;
            lastRenderWallNs = wallNowNs;
            return true;
        }
        if (dt <= RESYNC_GAP_NS) {
            long target = expectedSlotNs + pairPeriodNs;
            long err = tsNs - target;
            expectedSlotNs = target + ((err > 5000000L) ? (err >> 1) : (err >> 2));
            long nextPeriod = pairPeriodNs + (err >> 3);
            if (nextPeriod < TARGET_PAIR_NS) {
                nextPeriod = TARGET_PAIR_NS;
            } else if (nextPeriod > MAX_PAIR_NS) {
                nextPeriod = MAX_PAIR_NS;
            }
            pairPeriodNs = nextPeriod;
        } else {
            expectedSlotNs = tsNs;
            pairPeriodNs = TARGET_PAIR_NS;
        }

        if (lastRenderedStTsNs > 0L) {
            long rdt = tsNs - lastRenderedStTsNs;
            if ((rdt > 10000000L && rdt < EVEN_2_MIN_NS)
                    || (rdt > EVEN_2_MAX_NS && rdt < EVEN_4_MIN_NS)) {
                parityResyncs++;
            }
        }
        lastRenderedStTsNs = tsNs;
        if (wallNowNs > 0L) {
            lastRenderWallNs = wallNowNs;
        }
        return true;
    }

    public synchronized long pacedSkips() {
        return pacedSkips;
    }

    public synchronized long drainedFrames() {
        return drainedFrames;
    }

    public synchronized long parityResyncs() {
        return parityResyncs;
    }
}
