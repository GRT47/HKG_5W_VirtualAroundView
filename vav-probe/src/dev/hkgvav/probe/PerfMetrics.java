package dev.hkgvav.probe;

import java.util.Arrays;
import java.util.Locale;

/**
 * Pure-Java low-overhead runtime performance, timestamp, entry-timeline, and YUY2/NV21 outcome
 * instrumentation for P1 verification. Hot-path recording methods allocate zero objects.
 */
public final class PerfMetrics {
    public static final int RING_CAP = 2048;

    private final Object lock = new Object();

    // P1-1: Frame arrivals, drops, renders, fuse vs non-fuse draw times, render intervals
    private final int[] drawFuseUs = new int[RING_CAP];
    private int drawFuseIdx;
    private int drawFuseCount;

    private final int[] drawNonFuseUs = new int[RING_CAP];
    private int drawNonFuseIdx;
    private int drawNonFuseCount;

    private final int[] renIntervalUs = new int[RING_CAP];
    private int renIntervalIdx;
    private int renIntervalCount;

    private long camArrivals;
    private long camDrops;
    private long renFrames;
    private long fusedFrames;

    private long arrWinStartMs;
    private int arrWinFrames;
    private float liveArrFps;

    private long renWinStartMs;
    private int renWinFrames;
    private float liveRenFps;
    private long prevRenderNs = -1L;

    private double lastFuseP95Ms;
    private double lastNonFuseP95Ms;
    private final int[] rollingScratch = new int[64];

    // P1-2: SurfaceTexture.getTimestamp() clock domain & inter-frame interval histogram
    private final int[] tsDtUs = new int[RING_CAP];
    private int tsDtIdx;
    private int tsDtCount;

    private String tsDomain = "none";
    private long firstStTsNs = -1L;
    private long dUptimeMs;
    private long dMonoMs;
    private long dElapsedMs;
    private long prevStTsNs = -1L;
    private long tsZeroCount;
    private long tsLe0Count;
    private long tsLt10msCount;
    private long ts10to20msCount;
    private long ts20to40msCount;
    private long tsGe40msCount;

    // P1-3: Entry timeline (uptimeMillis)
    private long tGearRMs = -1L;
    private long tRcOpenInMs = -1L;
    private long tRcOpenOutMs = -1L;
    private long tRcStartInMs = -1L;
    private long tRcStartOutMs = -1L;
    private long tCam0OpenOkMs = -1L;
    private long tCam0StartOkMs = -1L;
    private long tFirstAvailMs = -1L;
    private long tFirstRenderMs = -1L;

    // P1-4: YUY2 vs NV21 first-attempt outcome
    private int firstAttemptFmt = -1;
    private long firstAttemptStartMs = -1L;
    private boolean firstAttemptOk;
    private long firstAttemptFirstFrameMs = -1L;
    private boolean retryTriggered;
    private String retryReason = "";
    private int retryFmt = -1;
    private long retryStartMs = -1L;
    private boolean retryOk;
    private long retryFirstFrameMs = -1L;
    private boolean fallbackTriggered;

    // P1-5: Process / Heap / SurfaceFlinger status
    private int pid = -1;
    private long heapStartKb = -1L;
    private long heapEndKb = -1L;
    private long heapMaxKb = -1L;
    private String sfStatus = "skipped";

    public void initProcessInfo(int pid, long heapUsedKb, long heapMaxKb) {
        synchronized (lock) {
            this.pid = pid;
            this.heapStartKb = heapUsedKb;
            this.heapMaxKb = heapMaxKb;
        }
    }

    public void setHeapEndKb(long heapUsedKb) {
        synchronized (lock) {
            this.heapEndKb = heapUsedKb;
        }
    }

    public void setSfStatus(String status) {
        synchronized (lock) {
            this.sfStatus = status == null ? "unknown" : status;
        }
    }

    public void applyEntryMarks(long gearRMs, long rcOpenInMs, long rcOpenOutMs,
                                long rcStartInMs, long rcStartOutMs) {
        synchronized (lock) {
            if (gearRMs >= 0L) this.tGearRMs = gearRMs;
            if (rcOpenInMs >= 0L) this.tRcOpenInMs = rcOpenInMs;
            if (rcOpenOutMs >= 0L) this.tRcOpenOutMs = rcOpenOutMs;
            if (rcStartInMs >= 0L) this.tRcStartInMs = rcStartInMs;
            if (rcStartOutMs >= 0L) this.tRcStartOutMs = rcStartOutMs;
        }
    }

    public void markCam0OpenOk(long nowMs) {
        synchronized (lock) {
            if (tCam0OpenOkMs < 0L) tCam0OpenOkMs = nowMs;
        }
    }

    public void markCam0StartOk(long nowMs, int fmt, boolean isRetry) {
        synchronized (lock) {
            if (!isRetry) {
                if (tCam0StartOkMs < 0L) tCam0StartOkMs = nowMs;
                firstAttemptFmt = fmt;
                firstAttemptStartMs = nowMs;
            } else {
                retryFmt = fmt;
                retryStartMs = nowMs;
            }
        }
    }

    public void markRetryTriggered(long nowMs, String reason) {
        synchronized (lock) {
            retryTriggered = true;
            retryReason = reason == null ? "" : reason;
            if (firstAttemptFirstFrameMs < 0L) {
                firstAttemptOk = false;
            }
        }
    }

    public void markFirstAvail(long nowMs, boolean isRetry) {
        synchronized (lock) {
            if (tFirstAvailMs < 0L) tFirstAvailMs = nowMs;
            if (!isRetry && !retryTriggered) {
                firstAttemptOk = true;
                if (firstAttemptFirstFrameMs < 0L) {
                    firstAttemptFirstFrameMs = nowMs;
                }
            } else if (isRetry) {
                retryOk = true;
                if (retryFirstFrameMs < 0L) {
                    retryFirstFrameMs = nowMs;
                }
            }
        }
    }

    public void markFallbackTriggered() {
        synchronized (lock) {
            fallbackTriggered = true;
        }
    }

    public void onFrameArrival(boolean alreadyPending, long nowMs) {
        synchronized (lock) {
            camArrivals++;
            if (alreadyPending) {
                camDrops++;
            }
            if (arrWinStartMs == 0L) {
                arrWinStartMs = nowMs;
            }
            arrWinFrames++;
            long dt = nowMs - arrWinStartMs;
            if (dt >= 1000L) {
                liveArrFps = (arrWinFrames * 1000.0f) / dt;
                arrWinStartMs = nowMs;
                arrWinFrames = 0;
            }
        }
    }

    public void onRenderFrameStart(long nowMs, long nowNs) {
        synchronized (lock) {
            if (tFirstRenderMs < 0L) {
                tFirstRenderMs = nowMs;
            }
            if (prevRenderNs > 0L) {
                long dtUsLong = (nowNs - prevRenderNs) / 1000L;
                int dtUs = (int) Math.max(0L, Math.min(5000000L, dtUsLong));
                renIntervalUs[renIntervalIdx] = dtUs;
                renIntervalIdx = (renIntervalIdx + 1) % RING_CAP;
                renIntervalCount++;
            }
            prevRenderNs = nowNs;

            if (renWinStartMs == 0L) {
                renWinStartMs = nowMs;
            }
            renWinFrames++;
            long dt = nowMs - renWinStartMs;
            if (dt >= 1000L) {
                liveRenFps = (renWinFrames * 1000.0f) / dt;
                renWinStartMs = nowMs;
                renWinFrames = 0;
                lastFuseP95Ms = recentP95Ms(drawFuseUs, drawFuseIdx, drawFuseCount);
                lastNonFuseP95Ms = recentP95Ms(drawNonFuseUs, drawNonFuseIdx, drawNonFuseCount);
            }
        }
    }

    public void onDrawFrameEnd(long drawUs, boolean didFuse) {
        int clamped = (int) Math.max(0L, Math.min(5000000L, drawUs));
        synchronized (lock) {
            renFrames++;
            if (didFuse) {
                fusedFrames++;
                drawFuseUs[drawFuseIdx] = clamped;
                drawFuseIdx = (drawFuseIdx + 1) % RING_CAP;
                drawFuseCount++;
            } else {
                drawNonFuseUs[drawNonFuseIdx] = clamped;
                drawNonFuseIdx = (drawNonFuseIdx + 1) % RING_CAP;
                drawNonFuseCount++;
            }
        }
    }

    public void onSurfaceTextureTimestamp(long stTsNs, long uptimeNs, long monoNs, long elapsedNs) {
        synchronized (lock) {
            if (stTsNs <= 0L) {
                tsZeroCount++;
                if ("none".equals(tsDomain)) {
                    tsDomain = "zero";
                }
                return;
            }
            if ("none".equals(tsDomain) || "zero".equals(tsDomain)) {
                firstStTsNs = stTsNs;
                dUptimeMs = (stTsNs - uptimeNs) / 1000000L;
                dMonoMs = (stTsNs - monoNs) / 1000000L;
                dElapsedMs = (elapsedNs > 0L) ? ((stTsNs - elapsedNs) / 1000000L) : Long.MIN_VALUE;
                tsDomain = classifyDomain(stTsNs, uptimeNs, monoNs, elapsedNs);
            }
            if (prevStTsNs > 0L) {
                long dtUsLong = (stTsNs - prevStTsNs) / 1000L;
                if (dtUsLong <= 0L) {
                    tsLe0Count++;
                } else {
                    if (dtUsLong < 10000L) {
                        tsLt10msCount++;
                    } else if (dtUsLong < 20000L) {
                        ts10to20msCount++;
                    } else if (dtUsLong < 40000L) {
                        ts20to40msCount++;
                    } else {
                        tsGe40msCount++;
                    }
                    int clamped = (int) Math.min(5000000L, dtUsLong);
                    tsDtUs[tsDtIdx] = clamped;
                    tsDtIdx = (tsDtIdx + 1) % RING_CAP;
                    tsDtCount++;
                }
            }
            prevStTsNs = stTsNs;
        }
    }

    private static String classifyDomain(long stTsNs, long uptimeNs, long monoNs, long elapsedNs) {
        if (stTsNs > 1000000000000000000L) {
            return "epoch_ns";
        }
        if (stTsNs > 1000000000000000L) {
            return "epoch_us";
        }
        long du = Math.abs(stTsNs - uptimeNs);
        long dm = Math.abs(stTsNs - monoNs);
        long de = (elapsedNs > 0L) ? Math.abs(stTsNs - elapsedNs) : Long.MAX_VALUE;
        long threshold = 10000000000L; // 10 seconds
        long best = Math.min(du, Math.min(dm, de));
        if (best <= threshold) {
            if (best == dm) return "monotonic";
            if (best == du) return "uptime";
            return "elapsed_realtime";
        }
        return "other";
    }

    private double recentP95Ms(int[] ring, int writeIdx, int totalCount) {
        int n = Math.min(rollingScratch.length, Math.min(RING_CAP, totalCount));
        if (n <= 0) return 0.0;
        for (int i = 0; i < n; i++) {
            int idx = (writeIdx - 1 - i + RING_CAP) % RING_CAP;
            rollingScratch[i] = ring[idx];
        }
        Arrays.sort(rollingScratch, 0, n);
        int p95Idx = Math.min(n - 1, (int) Math.ceil(n * 0.95) - 1);
        return rollingScratch[p95Idx] / 1000.0;
    }

    public static double[] percentilesMs(int[] ring, int totalCount) {
        int n = Math.min(RING_CAP, Math.max(0, totalCount));
        if (n == 0) {
            return new double[]{0.0, 0.0, 0.0, 0.0, 0.0};
        }
        int[] copy = new int[n];
        System.arraycopy(ring, 0, copy, 0, n);
        Arrays.sort(copy);
        return new double[]{
                copy[0] / 1000.0,
                copy[Math.min(n - 1, (n - 1) / 2)] / 1000.0,
                copy[Math.min(n - 1, (int) Math.ceil(n * 0.95) - 1)] / 1000.0,
                copy[Math.min(n - 1, (int) Math.ceil(n * 0.99) - 1)] / 1000.0,
                copy[n - 1] / 1000.0
        };
    }

    public float liveArrFps() {
        synchronized (lock) {
            return liveArrFps;
        }
    }

    public float liveRenFps() {
        synchronized (lock) {
            return liveRenFps;
        }
    }

    public long camDrops() {
        synchronized (lock) {
            return camDrops;
        }
    }

    public double lastFuseP95Ms() {
        synchronized (lock) {
            return lastFuseP95Ms;
        }
    }

    public double lastNonFuseP95Ms() {
        synchronized (lock) {
            return lastNonFuseP95Ms;
        }
    }

    public long camArrivals() {
        synchronized (lock) {
            return camArrivals;
        }
    }

    public long renFrames() {
        synchronized (lock) {
            return renFrames;
        }
    }

    public long fusedFrames() {
        synchronized (lock) {
            return fusedFrames;
        }
    }

    public String tsDomain() {
        synchronized (lock) {
            return tsDomain;
        }
    }

    public long ts10to20msCount() {
        synchronized (lock) {
            return ts10to20msCount;
        }
    }

    public long ts20to40msCount() {
        synchronized (lock) {
            return ts20to40msCount;
        }
    }

    public String reportSection(long durationMs) {
        synchronized (lock) {
            double durSec = Math.max(0.001, durationMs / 1000.0);
            double[] fuseP = percentilesMs(drawFuseUs, drawFuseCount);
            double[] nonFuseP = percentilesMs(drawNonFuseUs, drawNonFuseCount);
            double[] renIntP = percentilesMs(renIntervalUs, renIntervalCount);
            double[] tsDtP = percentilesMs(tsDtUs, tsDtCount);

            long anchor = (tGearRMs >= 0L) ? tGearRMs : ((tRcOpenInMs >= 0L) ? tRcOpenInMs : tRcStartInMs);
            StringBuilder sb = new StringBuilder();
            sb.append("=== P1 Instrumentation Report ===\n");
            sb.append(String.format(Locale.US,
                    "P1-1 cam_arrivals=%d (%.2f fps) drops=%d render_frames=%d (%.2f fps) fused=%d\n",
                    camArrivals, camArrivals / durSec, camDrops, renFrames, renFrames / durSec, fusedFrames));
            sb.append(String.format(Locale.US,
                    "P1-1 draw_fuse_ms(n=%d): min=%.2f p50=%.2f p95=%.2f p99=%.2f max=%.2f\n",
                    drawFuseCount, fuseP[0], fuseP[1], fuseP[2], fuseP[3], fuseP[4]));
            sb.append(String.format(Locale.US,
                    "P1-1 draw_nonfuse_ms(n=%d): min=%.2f p50=%.2f p95=%.2f p99=%.2f max=%.2f\n",
                    drawNonFuseCount, nonFuseP[0], nonFuseP[1], nonFuseP[2], nonFuseP[3], nonFuseP[4]));
            sb.append(String.format(Locale.US,
                    "P1-1 render_interval_ms(n=%d): min=%.2f p50=%.2f p95=%.2f p99=%.2f max=%.2f\n",
                    renIntervalCount, renIntP[0], renIntP[1], renIntP[2], renIntP[3], renIntP[4]));

            sb.append(String.format(Locale.US,
                    "P1-2 st_ts_domain=%s first_ns=%d d_uptime_ms=%d d_mono_ms=%d d_elapsed_ms=%s zeros=%d\n",
                    tsDomain, firstStTsNs, dUptimeMs, dMonoMs,
                    (dElapsedMs == Long.MIN_VALUE ? "na" : String.valueOf(dElapsedMs)),
                    tsZeroCount));
            sb.append(String.format(Locale.US,
                    "P1-2 st_ts_dt_ms(n=%d): p50=%.2f p95=%.2f | le0=%d lt10=%d b10_20=%d b20_40=%d ge40=%d\n",
                    tsDtCount, tsDtP[1], tsDtP[2],
                    tsLe0Count, tsLt10msCount, ts10to20msCount, ts20to40msCount, tsGe40msCount));

            sb.append("P1-3 timeline(rel_ms): gearR=").append(rel(tGearRMs, anchor))
                    .append(" rcOpenIn=").append(rel(tRcOpenInMs, anchor))
                    .append(" rcOpenOut=").append(rel(tRcOpenOutMs, anchor))
                    .append(" rcStartIn=").append(rel(tRcStartInMs, anchor))
                    .append(" rcStartOut=").append(rel(tRcStartOutMs, anchor))
                    .append(" cam0OpenOk=").append(rel(tCam0OpenOkMs, anchor))
                    .append(" cam0StartOk=").append(rel(tCam0StartOkMs, anchor))
                    .append(" firstAvail=").append(rel(tFirstAvailMs, anchor))
                    .append(" firstRender=").append(rel(tFirstRenderMs, anchor)).append('\n');

            sb.append(String.format(Locale.US,
                    "P1-4 attempt1_fmt=%d ok=%s firstFrameDelayMs=%s | retry=%s(%s) retry_fmt=%d ok=%s retryFrameDelayMs=%s fallback=%s\n",
                    firstAttemptFmt, firstAttemptOk,
                    (firstAttemptStartMs >= 0L && firstAttemptFirstFrameMs >= 0L) ? String.valueOf(firstAttemptFirstFrameMs - firstAttemptStartMs) : "na",
                    retryTriggered, retryReason, retryFmt, retryOk,
                    (retryStartMs >= 0L && retryFirstFrameMs >= 0L) ? String.valueOf(retryFirstFrameMs - retryStartMs) : "na",
                    fallbackTriggered));

            sb.append(String.format(Locale.US,
                    "P1-5 pid=%d heap_start_kb=%d heap_end_kb=%d heap_max_kb=%d sf=%s\n",
                    pid, heapStartKb, heapEndKb, heapMaxKb, sfStatus));
            return sb.toString();
        }
    }

    public String oneLineBootSummary(String mode, int w, int h, int fmt, long durationMs) {
        synchronized (lock) {
            double durSec = Math.max(0.001, durationMs / 1000.0);
            double[] fuseP = percentilesMs(drawFuseUs, drawFuseCount);
            double[] nonFuseP = percentilesMs(drawNonFuseUs, drawNonFuseCount);
            double[] renIntP = percentilesMs(renIntervalUs, renIntervalCount);
            long anchor = (tGearRMs >= 0L) ? tGearRMs : ((tRcOpenInMs >= 0L) ? tRcOpenInMs : tRcStartInMs);
            return String.format(Locale.US,
                    "P1_SUM mode=%s %dx%d fmt=%d arrFps=%.1f renFps=%.1f drops=%d fuseP95=%.2fms nonFuseP95=%.2fms intP95=%.2fms tsDom=%s b10_20=%d b20_40=%d rToOpen=%s rToRend=%s openToRend=%s a1Ok=%s retry=%s fb=%s",
                    mode, w, h, fmt,
                    camArrivals / durSec, renFrames / durSec, camDrops,
                    fuseP[2], nonFuseP[2], renIntP[2],
                    tsDomain, ts10to20msCount, ts20to40msCount,
                    rel(tRcOpenInMs, anchor), rel(tFirstRenderMs, anchor),
                    (tRcOpenInMs >= 0L && tFirstRenderMs >= 0L) ? String.valueOf(tFirstRenderMs - tRcOpenInMs) : "na",
                    firstAttemptOk, retryTriggered, fallbackTriggered);
        }
    }

    private static String rel(long t, long anchor) {
        if (t < 0L || anchor < 0L) return "na";
        return String.valueOf(t - anchor);
    }
}
