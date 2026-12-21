package dev.hkgvav.probe;

import android.media.MediaCodec;
import android.media.MediaCodecInfo;
import android.media.MediaCodecList;
import android.media.MediaFormat;
import android.media.MediaMuxer;
import android.os.Process;
import android.os.SystemClock;
import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.InputStreamReader;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.Charset;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Hardware/software H.264 + MP4 recorder fed via offscreen GL FBO + glReadPixels ->
 * non-blocking YUV420 byte-buffer MediaCodec + MediaMuxer (Android 4.4.2 API 19 compatible).
 * Uses getInputBuffers()/getOutputBuffers() and BUFFER_FLAG_END_OF_STREAM on input.
 */
@SuppressWarnings("deprecation")
public final class VavVideoRecorder {
    private static final String MIME_AVC = "video/avc";
    private static final int FMT_I420 = MediaCodecInfo.CodecCapabilities.COLOR_FormatYUV420Planar;
    private static final int FMT_NV12 = MediaCodecInfo.CodecCapabilities.COLOR_FormatYUV420SemiPlanar;
    private static final long IN_DEQUEUE_TIMEOUT_US = 20_000L;
    private static final long OUT_EOS_TIMEOUT_US = 50_000L;
    private static final long STARTUP_PROBE_WAIT_US = 80_000L;
    private static final long VENC_WAIT_TIMEOUT_MS = 1500L;
    private static final long EOS_WAIT_TIMEOUT_MS = 1800L;
    private static final long LOGCAT_DIAG_COOLDOWN_MS = 10_000L;
    private static final long USB_SYNC_POLL_MS = 400L;
    private static final long USB_SYNC_TIMEOUT_MS = 15_000L;
    private static final long LEGACY_GONE_FLUSH_GRACE_MS = 2_500L;

    private static final Object VENC_LOCK = new Object();
    private static final AtomicInteger USB_WATCH_GEN = new AtomicInteger(0);
    private static boolean vencBusy;
    private static boolean loggedCodecsOnce;
    private static long lastCodecDiagMs;

    private static final class CodecCandidate {
        final String name;
        final boolean isSoftware;
        final List<Integer> yuvFormats;

        CodecCandidate(String name, boolean isSoftware, List<Integer> yuvFormats) {
            this.name = name;
            this.isSoftware = isSoftware;
            this.yuvFormats = yuvFormats;
        }
    }

    private final ProbeSession session;
    private final File recDir;
    private final File partFile;
    private final File finalFile;

    private MediaCodec codec;
    private ByteBuffer[] initialInBufs;
    private ByteBuffer[] initialOutBufs;
    private MediaFormat pendingOutputFormat;
    private MediaMuxer muxer;
    private int width;
    private int height;
    private int colorFormat;
    private boolean semiPlanar;
    private String codecName = "none";

    // Pre-allocated zero-allocation frame pipeline buffers
    private ByteBuffer glReadbackBuf;
    private final Object slotLock = new Object();
    private byte[] slotRgba;
    private byte[] workRgba;
    private byte[] yuvBuf;
    private long slotPtsUs;
    private boolean slotReady;

    private volatile boolean running;
    private volatile boolean stopping;
    private volatile boolean aborted;
    private volatile long startUptimeMs;
    private volatile long eosDeadlineMs;

    private long recStartNs = -1L;
    private long lastSubmitNs = -1L;
    private final RecordingPolicy.PreviewPacing pacing = new RecordingPolicy.PreviewPacing();
    private long frameIntervalNs = RecordingPolicy.MIN_FRAME_INTERVAL_NS;
    private long lastSubmitPtsUs = -1L;
    private volatile int submittedFrames;
    private volatile int skippedBusyFrames;

    private int trackIndex = -1;
    private boolean muxerStarted;
    private int encodedFrames;
    private long lastMuxPtsUs = -1L;

    private Thread encThread;

    private VavVideoRecorder(ProbeSession session, File recDir, File partFile, File finalFile) {
        this.session = session;
        this.recDir = recDir;
        this.partFile = partFile;
        this.finalFile = finalFile;
    }

    public static void cancelPendingUsbWatch() {
        USB_WATCH_GEN.incrementAndGet();
    }

    /**
     * Allocates MediaCodec (byte-buffer YUV420) + MediaMuxer on a background worker thread;
     * never blocks reverse entry. Returns null if encoder initialization fails.
     */
    public static VavVideoRecorder createAndPrepare(ProbeSession session) {
        cancelPendingUsbWatch();
        if (session == null || !session.isActive()) {
            return null;
        }
        File root = new File(ProbeSession.ROOT_DIR);
        File recDir = new File(root, RecordingPolicy.RECORDINGS_SUBDIR);
        if (!recDir.exists()) {
            recDir.mkdirs();
        }
        recDir.setReadable(true, false);
        recDir.setWritable(true, false);
        recDir.setExecutable(true, false);

        RecordingPolicy.enforceLocalRetention(
                recDir,
                RecordingPolicy.LOCAL_CAP_BYTES,
                RecordingPolicy.LOCAL_MAX_FILES,
                RecordingPolicy.STALE_PART_AGE_MS,
                System.currentTimeMillis());

        String base = RecordingPolicy.nextClipBaseName(System.currentTimeMillis());
        File part = new File(recDir, base + ".mp4.part");
        File dest = new File(recDir, base + ".mp4");
        VavVideoRecorder rec = new VavVideoRecorder(session, recDir, part, dest);
        if (!rec.prepare()) {
            if (session.isActive()) {
                session.setRecordingState(RecordingPolicy.REC_STATE_FAILED);
                ReadyBanner.show(
                        session.appContext(),
                        "녹화 시작 실패",
                        ReadyBanner.ACCENT_ERROR,
                        3000L);
            }
            return null;
        }
        return rec;
    }

    private boolean prepare() {
        synchronized (VENC_LOCK) {
            long deadline = SystemClock.uptimeMillis() + VENC_WAIT_TIMEOUT_MS;
            while (vencBusy) {
                long rem = deadline - SystemClock.uptimeMillis();
                if (rem <= 0L) {
                    BootLogger.logAlways("vav_rec skip: previous encoder still busy");
                    session.addEvent("vav_rec_skip_busy");
                    return false;
                }
                try {
                    VENC_LOCK.wait(rem);
                } catch (InterruptedException ignored) {
                    return false;
                }
            }
            vencBusy = true;
        }

        boolean handoffToWorker = false;
        boolean logCodecDiagOnFail = false;
        try {
            if (!session.isActive()) {
                return false;
            }
            List<CodecCandidate> candidates = discoverAvcEncoders();
            if (candidates.isEmpty()) {
                BootLogger.logAlways("vav_rec err: no video/avc byte-buffer encoder found");
                session.addEvent("vav_rec_err=no_avc_encoder");
                return false;
            }

            StringBuilder errs = new StringBuilder();
            for (int c = 0; c < candidates.size() && codec == null; c++) {
                CodecCandidate cand = candidates.get(c);
                int[][] profiles = RecordingPolicy.encoderProfiles(cand.isSoftware);
                for (int p = 0; p < profiles.length && codec == null; p++) {
                    int w = profiles[p][0];
                    int h = profiles[p][1];
                    int br = profiles[p][2];
                    for (int f = 0; f < cand.yuvFormats.size() && codec == null; f++) {
                        int colorFmt = cand.yuvFormats.get(f).intValue();
                        MediaCodec mc = null;
                        String stage = "create";
                        try {
                            MediaFormat fmt = MediaFormat.createVideoFormat(MIME_AVC, w, h);
                            fmt.setInteger(MediaFormat.KEY_COLOR_FORMAT, colorFmt);
                            fmt.setInteger(MediaFormat.KEY_BIT_RATE, br);
                            fmt.setInteger(MediaFormat.KEY_FRAME_RATE, RecordingPolicy.DEFAULT_FPS);
                            fmt.setInteger(MediaFormat.KEY_I_FRAME_INTERVAL, RecordingPolicy.I_FRAME_INTERVAL_SEC);

                            mc = MediaCodec.createByCodecName(cand.name);
                            stage = "configure";
                            mc.configure(fmt, null, null, MediaCodec.CONFIGURE_FLAG_ENCODE);
                            stage = "start";
                            mc.start();

                            stage = "probe_bufs";
                            ByteBuffer[] probedIn = mc.getInputBuffers();
                            ByteBuffer[] probedOut = mc.getOutputBuffers();
                            int minYuvBytes = w * h * 3 / 2;
                            if (probedIn == null || probedIn.length == 0 || probedOut == null || probedOut.length == 0
                                    || probedIn[0] == null || probedIn[0].capacity() < minYuvBytes) {
                                int cap = (probedIn != null && probedIn.length > 0 && probedIn[0] != null)
                                        ? probedIn[0].capacity() : -1;
                                throw new IllegalStateException("bad_bufs inLen="
                                        + (probedIn != null ? probedIn.length : -1)
                                        + " outLen=" + (probedOut != null ? probedOut.length : -1)
                                        + " cap=" + cap + "<" + minYuvBytes);
                            }

                            stage = "probe_async";
                            MediaCodec.BufferInfo probeInfo = new MediaCodec.BufferInfo();
                            MediaFormat probedOutFmt = null;
                            for (int attempt = 0; attempt < 6; attempt++) {
                                long waitUs = (attempt == 0) ? STARTUP_PROBE_WAIT_US : 0L;
                                int outIdx = mc.dequeueOutputBuffer(probeInfo, waitUs);
                                if (outIdx == MediaCodec.INFO_TRY_AGAIN_LATER) {
                                    break;
                                } else if (outIdx == MediaCodec.INFO_OUTPUT_BUFFERS_CHANGED) {
                                    probedOut = mc.getOutputBuffers();
                                } else if (outIdx == MediaCodec.INFO_OUTPUT_FORMAT_CHANGED) {
                                    probedOutFmt = mc.getOutputFormat();
                                } else if (outIdx >= 0) {
                                    mc.releaseOutputBuffer(outIdx, false);
                                }
                            }
                            if (probedOutFmt == null) {
                                ByteBuffer[] sanityIn = mc.getInputBuffers();
                                if (sanityIn == null || sanityIn.length == 0) {
                                    throw new IllegalStateException("post_probe_inbufs_empty");
                                }
                            }

                            this.codec = mc;
                            this.initialInBufs = probedIn;
                            this.initialOutBufs = probedOut;
                            this.pendingOutputFormat = probedOutFmt;
                            this.width = w;
                            this.height = h;
                            this.colorFormat = colorFmt;
                            this.semiPlanar = (colorFmt == FMT_NV12);
                            this.codecName = cand.name;
                        } catch (Throwable t) {
                            if (errs.length() < 600) {
                                if (errs.length() > 0) errs.append("; ");
                                errs.append(cand.name).append('@').append(w).append('x').append(h)
                                        .append("/fmt").append(colorFmt).append('(').append(stage).append("):")
                                        .append(t.getClass().getSimpleName());
                                if (t.getMessage() != null) {
                                    errs.append('[').append(t.getMessage()).append(']');
                                }
                            }
                            if (mc != null) {
                                try { mc.stop(); } catch (Throwable ignored) {}
                                try { mc.release(); } catch (Throwable ignored) {}
                            }
                        }
                    }
                }
            }

            if (this.codec == null) {
                BootLogger.logAlways("vav_rec open_err: " + errs);
                session.addEvent("vav_rec_open_err");
                logCodecDiagOnFail = true;
                return false;
            }

            int rgbaBytes = width * height * 4;
            int yuvBytes = width * height * 3 / 2;
            this.glReadbackBuf = ByteBuffer.allocateDirect(rgbaBytes).order(ByteOrder.nativeOrder());
            this.slotRgba = new byte[rgbaBytes];
            this.workRgba = new byte[rgbaBytes];
            this.yuvBuf = new byte[yuvBytes];

            if (partFile.exists()) {
                partFile.delete();
            }
            this.muxer = new MediaMuxer(partFile.getAbsolutePath(), MediaMuxer.OutputFormat.MUXER_OUTPUT_MPEG_4);
            this.running = true;
            this.startUptimeMs = SystemClock.uptimeMillis();

            Thread et = new Thread(new Runnable() {
                @Override
                public void run() {
                    encodeLoop();
                }
            }, "vav-rec-enc");
            et.setPriority(Thread.MIN_PRIORITY + 2);
            et.setDaemon(true);
            this.encThread = et;
            et.start();
            handoffToWorker = true;

            String startMsg = String.format(Locale.US,
                    "vav_rec start file=%s codec=%s %dx%d@%dfps fmt=%d earlyFmt=%s",
                    finalFile.getName(), codecName, width, height, RecordingPolicy.DEFAULT_FPS,
                    colorFormat, pendingOutputFormat != null);
            BootLogger.logAlways(startMsg);
            session.addEvent(startMsg);
            return true;
        } catch (Throwable t) {
            BootLogger.logAlways("vav_rec prepare err: " + t);
            session.addEvent("vav_rec_prepare_err=" + t);
            cleanupFailedPrepare();
            logCodecDiagOnFail = true;
            return false;
        } finally {
            if (!handoffToWorker) {
                synchronized (VENC_LOCK) {
                    vencBusy = false;
                    VENC_LOCK.notifyAll();
                }
                if (logCodecDiagOnFail) {
                    logCodecLogcatSnippetThrottled();
                }
            }
        }
    }

    private void cleanupFailedPrepare() {
        running = false;
        if (muxer != null) {
            try { muxer.release(); } catch (Throwable ignored) {}
            muxer = null;
        }
        if (codec != null) {
            try { codec.stop(); } catch (Throwable ignored) {}
            try { codec.release(); } catch (Throwable ignored) {}
            codec = null;
        }
        if (partFile.exists()) {
            partFile.delete();
        }
    }

    private static List<CodecCandidate> discoverAvcEncoders() {
        List<CodecCandidate> list = new ArrayList<CodecCandidate>();
        StringBuilder allEncDesc = new StringBuilder();
        StringBuilder avcDesc = new StringBuilder();
        int count = MediaCodecList.getCodecCount();
        for (int i = 0; i < count; i++) {
            MediaCodecInfo info = MediaCodecList.getCodecInfoAt(i);
            if (info == null || !info.isEncoder()) continue;
            String name = info.getName();
            String[] types = info.getSupportedTypes();
            if (types == null) continue;

            if (allEncDesc.length() < 400) {
                if (allEncDesc.length() > 0) allEncDesc.append(", ");
                allEncDesc.append(name).append('[');
                for (int t = 0; t < types.length; t++) {
                    if (t > 0) allEncDesc.append('/');
                    allEncDesc.append(types[t]);
                }
                allEncDesc.append(']');
            }

            boolean supportsAvc = false;
            for (int t = 0; t < types.length; t++) {
                if (MIME_AVC.equalsIgnoreCase(types[t])) {
                    supportsAvc = true;
                    break;
                }
            }
            if (!supportsAvc) continue;

            boolean hasPlanar = false;
            boolean hasSemi = false;
            try {
                MediaCodecInfo.CodecCapabilities caps = info.getCapabilitiesForType(MIME_AVC);
                if (caps != null && caps.colorFormats != null) {
                    for (int k = 0; k < caps.colorFormats.length; k++) {
                        int cf = caps.colorFormats[k];
                        if (cf == FMT_I420) hasPlanar = true;
                        else if (cf == FMT_NV12) hasSemi = true;
                    }
                }
            } catch (Throwable ignored) {
            }

            List<Integer> fmts = new ArrayList<Integer>(2);
            if (hasPlanar) fmts.add(Integer.valueOf(FMT_I420));
            if (hasSemi) fmts.add(Integer.valueOf(FMT_NV12));
            if (fmts.isEmpty()) {
                // Probe both standard YUV420 formats even if capabilities list omitted them
                fmts.add(Integer.valueOf(FMT_I420));
                fmts.add(Integer.valueOf(FMT_NV12));
            }

            boolean isSw = name != null && name.startsWith("OMX.google.");
            list.add(new CodecCandidate(name, isSw, fmts));
            if (avcDesc.length() > 0) avcDesc.append(", ");
            avcDesc.append(name).append("(i420=").append(hasPlanar).append(",nv12=").append(hasSemi).append(')');
        }

        Collections.sort(list, new Comparator<CodecCandidate>() {
            @Override
            public int compare(CodecCandidate a, CodecCandidate b) {
                if (a.isSoftware != b.isSoftware) return a.isSoftware ? 1 : -1;
                return a.name.compareTo(b.name);
            }
        });

        if (!loggedCodecsOnce) {
            loggedCodecsOnce = true;
            BootLogger.logAlways("vav_rec_all_codecs: " + (allEncDesc.length() > 0 ? allEncDesc.toString() : "none"));
            BootLogger.logAlways("vav_rec_avc_yuv: " + (avcDesc.length() > 0 ? avcDesc.toString() : "none"));
        }
        return list;
    }

    public int width() {
        return width;
    }

    public int height() {
        return height;
    }

    public ByteBuffer readbackBuffer() {
        return glReadbackBuf;
    }

    public boolean isActive() {
        return running && !stopping;
    }

    public boolean isDurationExceeded(long nowUptimeMs) {
        return running && !stopping && startUptimeMs > 0L
                && (nowUptimeMs - startUptimeMs) >= RecordingPolicy.MAX_DURATION_MS;
    }

    public void notePreviewRender(long nowNs) {
        if (!session.config().cn7StockUi) return;
        long interval = pacing.onRender(nowNs);
        if (interval != frameIntervalNs) {
            frameIntervalNs = interval;
            session.addEvent("cn7_rec_interval_ms=" + (interval / 1_000_000L));
        }
    }

    public boolean isOverdue(long nowNs) {
        return lastSubmitNs < 0L || (nowNs - lastSubmitNs) >= (frameIntervalNs * 2L);
    }

    /**
     * Checks pacing interval AND ensures the background encoder slot is empty so the GL thread
     * skips FBO render + glReadPixels whenever the software encoder is still busy.
     */
    public boolean shouldAcceptFrame(long nowNs) {
        if (!running || stopping) {
            return false;
        }
        if (lastSubmitNs >= 0L && (nowNs - lastSubmitNs) < frameIntervalNs) {
            return false;
        }
        synchronized (slotLock) {
            if (slotReady) {
                skippedBusyFrames++;
                return false;
            }
        }
        return true;
    }

    /**
     * Copies GL readback RGBA bytes into the reusable slot and wakes the encoder worker.
     */
    public void submitRgbaFrame(ByteBuffer rgbaBuf, long nowNs) {
        if (!running || stopping || rgbaBuf == null) {
            return;
        }
        if (recStartNs < 0L) {
            recStartNs = nowNs;
        }
        long ptsUs = RecordingPolicy.clampMonotonicUs((nowNs - recStartNs) / 1000L, lastSubmitPtsUs);
        synchronized (slotLock) {
            if (slotReady || !running || stopping) {
                skippedBusyFrames++;
                return;
            }
            rgbaBuf.position(0);
            rgbaBuf.get(slotRgba, 0, slotRgba.length);
            slotPtsUs = ptsUs;
            slotReady = true;
            lastSubmitNs = nowNs;
            lastSubmitPtsUs = ptsUs;
            submittedFrames++;
            slotLock.notifyAll();
        }
    }

    public void stopAsync(String reason) {
        beginStop(reason, false);
    }

    public void abortAsync(String reason) {
        beginStop(reason, true);
    }

    private void beginStop(String reason, boolean abort) {
        if (abort) {
            this.aborted = true;
        }
        if (stopping) {
            return;
        }
        stopping = true;
        running = false;
        if (!abort && (submittedFrames > 0 || muxerStarted)) {
            session.setRecordingState(RecordingPolicy.REC_STATE_SAVING);
            ReadyBanner.show(
                    session.appContext(),
                    RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_SAVING, 0L, 0L, false),
                    ReadyBanner.ACCENT_SAVING,
                    8000L);
        } else if (abort) {
            session.setRecordingState(RecordingPolicy.REC_STATE_IDLE);
        }
        eosDeadlineMs = SystemClock.uptimeMillis() + EOS_WAIT_TIMEOUT_MS;
        synchronized (slotLock) {
            slotLock.notifyAll();
        }
    }

    private void encodeLoop() {
        try {
            Process.setThreadPriority(Process.THREAD_PRIORITY_BACKGROUND);
        } catch (Throwable ignored) {
        }

        boolean muxerOk = true;
        String errDetail = "";
        String stage = "in_bufs";
        MediaCodec.BufferInfo info = new MediaCodec.BufferInfo();
        ByteBuffer[] inBufs = this.initialInBufs;
        ByteBuffer[] outBufs = this.initialOutBufs;
        this.initialInBufs = null;
        this.initialOutBufs = null;

        try {
            if (inBufs == null) {
                stage = "in_bufs";
                inBufs = codec.getInputBuffers();
            }
            if (outBufs == null) {
                stage = "out_bufs";
                outBufs = codec.getOutputBuffers();
            }

            while (true) {
                long framePtsUs = 0L;
                boolean hasFrame = false;
                synchronized (slotLock) {
                    while (!slotReady && !stopping) {
                        try {
                            slotLock.wait(50L);
                        } catch (InterruptedException ignored) {
                            if (stopping) break;
                        }
                    }
                    if (slotReady) {
                        byte[] tmp = workRgba;
                        workRgba = slotRgba;
                        slotRgba = tmp;
                        framePtsUs = slotPtsUs;
                        slotReady = false;
                        hasFrame = true;
                    } else if (stopping) {
                        break;
                    }
                }

                if (hasFrame) {
                    RecordingPolicy.rgbaBottomUpToYuv420(workRgba, width, height, yuvBuf, semiPlanar);
                    stage = "deq_in";
                    int inIdx = codec.dequeueInputBuffer(IN_DEQUEUE_TIMEOUT_US);
                    if (inIdx >= 0) {
                        ByteBuffer inBuf = inBufs[inIdx];
                        inBuf.clear();
                        if (inBuf.capacity() >= yuvBuf.length) {
                            inBuf.put(yuvBuf);
                            stage = "q_in";
                            codec.queueInputBuffer(inIdx, 0, yuvBuf.length, framePtsUs, 0);
                        } else {
                            stage = "q_in";
                            codec.queueInputBuffer(inIdx, 0, 0, framePtsUs, 0);
                            muxerOk = false;
                            errDetail = "inbuf_small:" + inBuf.capacity();
                            break;
                        }
                    }
                }

                stage = "drain";
                DrainResult dr = drainOutput(info, outBufs, 0L);
                outBufs = dr.outBufs;
                if (dr.error != null) {
                    muxerOk = false;
                    errDetail = dr.error;
                    break;
                }
                if (dr.sawEos) {
                    break;
                }
            }

            // Send EOS via byte-buffer input and drain remaining encoded frames
            if (muxerOk) {
                if (submittedFrames <= 0) {
                    if (errDetail.length() == 0) {
                        errDetail = "no_frames";
                    }
                } else {
                    boolean eosQueued = false;
                    boolean sawEosEarly = false;
                    for (int attempt = 0; attempt < 6 && !eosQueued && muxerOk; attempt++) {
                        stage = "eos_deq_in";
                        int inIdx = codec.dequeueInputBuffer(150_000L);
                        if (inIdx >= 0) {
                            ByteBuffer inBuf = inBufs[inIdx];
                            inBuf.clear();
                            long eosPts = Math.max(0L, lastSubmitPtsUs) + 1_000L;
                            stage = "eos_q_in";
                            codec.queueInputBuffer(inIdx, 0, 0, eosPts, MediaCodec.BUFFER_FLAG_END_OF_STREAM);
                            eosQueued = true;
                        } else {
                            stage = "eos_drain";
                            DrainResult preDr = drainOutput(info, outBufs, 10_000L);
                            outBufs = preDr.outBufs;
                            if (preDr.error != null) {
                                muxerOk = false;
                                errDetail = preDr.error;
                                break;
                            }
                            if (preDr.sawEos) {
                                sawEosEarly = true;
                                break;
                            }
                        }
                    }
                    if (muxerOk && eosQueued && !sawEosEarly) {
                        if (eosDeadlineMs <= 0L) {
                            eosDeadlineMs = SystemClock.uptimeMillis() + EOS_WAIT_TIMEOUT_MS;
                        }
                        while (SystemClock.uptimeMillis() < eosDeadlineMs) {
                            stage = "eos_drain";
                            DrainResult dr = drainOutput(info, outBufs, OUT_EOS_TIMEOUT_US);
                            outBufs = dr.outBufs;
                            if (dr.error != null) {
                                muxerOk = false;
                                errDetail = dr.error;
                                break;
                            }
                            if (dr.sawEos) {
                                break;
                            }
                        }
                    } else if (muxerOk && !eosQueued && !sawEosEarly) {
                        errDetail = "eos_in_timeout";
                    }
                }
            }
        } catch (Throwable t) {
            muxerOk = false;
            errDetail = stage + ":" + t;
        } finally {
            running = false;
            stopping = true;

            boolean muxerStoppedOk = false;
            if (muxer != null) {
                if (muxerStarted) {
                    try {
                        muxer.stop();
                        muxerStoppedOk = true;
                    } catch (Throwable t) {
                        muxerOk = false;
                        if (errDetail.length() == 0) errDetail = "mux_stop:" + t;
                    }
                } else {
                    muxerOk = false;
                }
                try { muxer.release(); } catch (Throwable ignored) {}
                muxer = null;
            }
            if (codec != null) {
                try { codec.stop(); } catch (Throwable ignored) {}
                try { codec.release(); } catch (Throwable ignored) {}
                codec = null;
            }

            synchronized (VENC_LOCK) {
                vencBusy = false;
                VENC_LOCK.notifyAll();
            }

            if (!muxerOk) {
                logCodecLogcatSnippetThrottled();
            }

            long elapsedMs = (startUptimeMs > 0L)
                    ? Math.max(0L, SystemClock.uptimeMillis() - startUptimeMs)
                    : 0L;
            long partBytes = partFile.exists() ? partFile.length() : 0L;
            if (!aborted && muxerStoppedOk && RecordingPolicy.shouldKeepClip(encodedFrames, partBytes)) {
                boolean renamed = partFile.renameTo(finalFile);
                File out = renamed ? finalFile : partFile;
                out.setReadable(true, false);
                long finalBytes = out.length();
                RecordingPolicy.enforceLocalRetention(
                        recDir,
                        RecordingPolicy.LOCAL_CAP_BYTES,
                        RecordingPolicy.LOCAL_MAX_FILES,
                        RecordingPolicy.STALE_PART_AGE_MS,
                        System.currentTimeMillis());
                session.setRecordingState(RecordingPolicy.REC_STATE_SAVED);
                File rootDir = new File(ProbeSession.ROOT_DIR);
                String usbState = readSmallText(new File(rootDir, RecordingPolicy.USB_STATE_FILE));
                if (RecordingPolicy.isUsbMarkedAbsent(usbState)) {
                    ReadyBanner.show(
                            session.appContext(),
                            RecordingPolicy.formatInternalOnlyBannerText(finalBytes, elapsedMs, !muxerOk),
                            ReadyBanner.ACCENT_READY,
                            3500L);
                } else {
                    ReadyBanner.show(
                            session.appContext(),
                            RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_SAVED, finalBytes, elapsedMs, !muxerOk),
                            ReadyBanner.ACCENT_SAVING,
                            USB_SYNC_TIMEOUT_MS + 1500L);
                    startUsbSyncWatcher(session, rootDir, out, finalBytes, elapsedMs, !muxerOk);
                }
                String partialSuffix = muxerOk
                        ? ""
                        : String.format(Locale.US, " partial=true err=%s", errDetail);
                String msg = String.format(Locale.US,
                        "vav_rec saved file=%s frames=%d sub=%d skip=%d bytes=%d codec=%s %dx%d fmt=%d%s",
                        out.getName(), encodedFrames, submittedFrames, skippedBusyFrames,
                        finalBytes, codecName, width, height, colorFormat, partialSuffix);
                BootLogger.logAlways(msg);
                session.addEvent(msg);
            } else {
                if (partFile.exists()) {
                    partFile.delete();
                }
                if (!aborted) {
                    boolean shortDiscard = muxerOk && (errDetail.length() == 0 || "no_frames".equals(errDetail));
                    int st = shortDiscard ? RecordingPolicy.REC_STATE_DISCARDED : RecordingPolicy.REC_STATE_FAILED;
                    session.setRecordingState(st);
                    ReadyBanner.show(
                            session.appContext(),
                            RecordingPolicy.formatBannerText(st, 0L, elapsedMs, false),
                            shortDiscard ? ReadyBanner.ACCENT_DISCARDED : ReadyBanner.ACCENT_ERROR,
                            shortDiscard ? 2500L : 3500L);
                } else {
                    session.setRecordingState(RecordingPolicy.REC_STATE_IDLE);
                }
                String msg = String.format(Locale.US,
                        "vav_rec discarded file=%s frames=%d sub=%d skip=%d bytes=%d ok=%s abort=%s codec=%s %dx%d fmt=%d err=%s",
                        finalFile.getName(), encodedFrames, submittedFrames, skippedBusyFrames,
                        partBytes, muxerOk, aborted, codecName, width, height, colorFormat, errDetail);
                BootLogger.logAlways(msg);
                session.addEvent(msg);
            }
        }
    }

    private static final class DrainResult {
        ByteBuffer[] outBufs;
        boolean sawEos;
        String error;
    }

    private DrainResult drainOutput(MediaCodec.BufferInfo info, ByteBuffer[] outBufs, long firstTimeoutUs) {
        DrainResult res = new DrainResult();
        res.outBufs = outBufs;
        long timeoutUs = firstTimeoutUs;
        while (true) {
            int idx;
            try {
                idx = codec.dequeueOutputBuffer(info, timeoutUs);
            } catch (Throwable t) {
                res.error = "dequeue_out:" + t;
                return res;
            }
            timeoutUs = 0L;

            if (idx == MediaCodec.INFO_TRY_AGAIN_LATER) {
                return res;
            }
            if (idx == MediaCodec.INFO_OUTPUT_BUFFERS_CHANGED) {
                try {
                    res.outBufs = codec.getOutputBuffers();
                } catch (Throwable t) {
                    res.error = "out_bufs_chg:" + t;
                    return res;
                }
                continue;
            }
            if (idx == MediaCodec.INFO_OUTPUT_FORMAT_CHANGED) {
                try {
                    MediaFormat outFmt = codec.getOutputFormat();
                    if (!muxerStarted && pendingOutputFormat == null) {
                        pendingOutputFormat = outFmt;
                    }
                } catch (Throwable t) {
                    res.error = "out_fmt:" + t;
                    return res;
                }
                continue;
            }
            if (idx < 0) {
                continue;
            }

            try {
                ByteBuffer buf = (res.outBufs != null && idx < res.outBufs.length) ? res.outBufs[idx] : null;
                boolean isConfig = (info.flags & MediaCodec.BUFFER_FLAG_CODEC_CONFIG) != 0;
                boolean isEos = (info.flags & MediaCodec.BUFFER_FLAG_END_OF_STREAM) != 0;

                if (!isConfig && buf != null && info.size > 0) {
                    if (!muxerStarted) {
                        if (pendingOutputFormat == null) {
                            pendingOutputFormat = codec.getOutputFormat();
                        }
                        if (pendingOutputFormat != null) {
                            trackIndex = muxer.addTrack(pendingOutputFormat);
                            muxer.start();
                            muxerStarted = true;
                        }
                    }
                    if (muxerStarted) {
                        long clampedUs = RecordingPolicy.clampMonotonicUs(info.presentationTimeUs, lastMuxPtsUs);
                        lastMuxPtsUs = clampedUs;
                        info.presentationTimeUs = clampedUs;
                        buf.position(info.offset);
                        buf.limit(info.offset + info.size);
                        muxer.writeSampleData(trackIndex, buf, info);
                        encodedFrames++;
                    }
                }
                codec.releaseOutputBuffer(idx, false);
                if (isEos) {
                    res.sawEos = true;
                    return res;
                }
            } catch (Throwable t) {
                try { codec.releaseOutputBuffer(idx, false); } catch (Throwable ignored) {}
                res.error = "write:" + t;
                return res;
            }
        }
    }

    private static void logCodecLogcatSnippetThrottled() {
        long nowMs = SystemClock.uptimeMillis();
        synchronized (VENC_LOCK) {
            if (nowMs - lastCodecDiagMs < LOGCAT_DIAG_COOLDOWN_MS && lastCodecDiagMs > 0L) {
                return;
            }
            lastCodecDiagMs = nowMs;
        }
        java.lang.Process p = null;
        BufferedReader br = null;
        try {
            p = Runtime.getRuntime().exec(new String[] {
                    "logcat", "-d", "-v", "time",
                    "SoftAVCEncoder:V", "ACodec:V", "OMXNodeInstance:V",
                    "MediaCodec:V", "MPEG4Writer:V", "MediaMuxer:V", "*:S"
            });
            br = new BufferedReader(new InputStreamReader(p.getInputStream()));
            List<String> tail = new ArrayList<String>(12);
            String line;
            while ((line = br.readLine()) != null) {
                if (tail.size() >= 12) {
                    tail.remove(0);
                }
                tail.add(line);
            }
            if (!tail.isEmpty()) {
                StringBuilder sb = new StringBuilder();
                for (int i = 0; i < tail.size(); i++) {
                    String s = tail.get(i);
                    if (sb.length() + s.length() + 1 > 1200) {
                        break;
                    }
                    if (i > 0) sb.append('\n');
                    sb.append(s);
                }
                if (sb.length() > 0) {
                    BootLogger.logAlways("vav_rec_logcat:\n" + sb);
                }
            }
        } catch (Throwable ignored) {
        } finally {
            if (br != null) {
                try { br.close(); } catch (Throwable ignored) {}
            }
            if (p != null) {
                try { p.destroy(); } catch (Throwable ignored) {}
            }
        }
    }

    private static void startUsbSyncWatcher(
            final ProbeSession sess,
            final File rootDir,
            final File clipFile,
            final long finalBytes,
            final long elapsedMs,
            final boolean partial) {
        final int myGen = USB_WATCH_GEN.incrementAndGet();
        final String clipName = clipFile.getName();
        final File syncDoneFile = new File(rootDir, RecordingPolicy.USB_SYNC_DONE_FILE);
        final File usbStateFile = new File(rootDir, RecordingPolicy.USB_STATE_FILE);
        Thread t = new Thread(new Runnable() {
            @Override
            public void run() {
                try {
                    Process.setThreadPriority(Process.THREAD_PRIORITY_BACKGROUND);
                } catch (Throwable ignored) {
                }
                long startMs = SystemClock.uptimeMillis();
                long deadlineMs = startMs + USB_SYNC_TIMEOUT_MS;
                long goneSinceMs = -1L;
                int okAccent = partial ? ReadyBanner.ACCENT_PARTIAL : ReadyBanner.ACCENT_SAVED;
                while (SystemClock.uptimeMillis() < deadlineMs) {
                    if (USB_WATCH_GEN.get() != myGen) {
                        return;
                    }
                    String marker = readSmallText(syncDoneFile);
                    if (RecordingPolicy.isClipListedInSyncMarker(marker, clipName)) {
                        sess.setRecordingState(RecordingPolicy.REC_STATE_USB_SAVED);
                        ReadyBanner.show(
                                sess.appContext(),
                                RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_USB_SAVED, finalBytes, elapsedMs, partial),
                                okAccent,
                                4500L);
                        BootLogger.logAlways("vav_rec usb_synced file=" + clipName
                                + " waitMs=" + (SystemClock.uptimeMillis() - startMs));
                        return;
                    }
                    String usbSt = readSmallText(usbStateFile);
                    if (RecordingPolicy.isUsbMarkedAbsent(usbSt)) {
                        ReadyBanner.show(
                                sess.appContext(),
                                RecordingPolicy.formatInternalOnlyBannerText(finalBytes, elapsedMs, partial),
                                ReadyBanner.ACCENT_READY,
                                3500L);
                        BootLogger.logAlways("vav_rec usb_absent file=" + clipName
                                + " waitMs=" + (SystemClock.uptimeMillis() - startMs));
                        return;
                    }
                    if (!clipFile.exists()) {
                        long nowMs = SystemClock.uptimeMillis();
                        if (goneSinceMs < 0L) {
                            goneSinceMs = nowMs;
                        } else if ((nowMs - goneSinceMs) >= LEGACY_GONE_FLUSH_GRACE_MS) {
                            sess.setRecordingState(RecordingPolicy.REC_STATE_USB_SAVED);
                            ReadyBanner.show(
                                    sess.appContext(),
                                    RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_USB_SAVED, finalBytes, elapsedMs, partial),
                                    okAccent,
                                    4500L);
                            BootLogger.logAlways("vav_rec usb_synced_legacy file=" + clipName
                                    + " waitMs=" + (nowMs - startMs));
                            return;
                        }
                    }
                    try {
                        Thread.sleep(USB_SYNC_POLL_MS);
                    } catch (InterruptedException ignored) {
                        return;
                    }
                }
                if (USB_WATCH_GEN.get() != myGen) {
                    return;
                }
                if (!clipFile.exists()) {
                    sess.setRecordingState(RecordingPolicy.REC_STATE_USB_SAVED);
                    ReadyBanner.show(
                            sess.appContext(),
                            RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_USB_SAVED, finalBytes, elapsedMs, partial),
                            okAccent,
                            4500L);
                } else {
                    ReadyBanner.show(
                            sess.appContext(),
                            RecordingPolicy.formatUsbPendingTimeoutBannerText(),
                            ReadyBanner.ACCENT_DISCARDED,
                            3000L);
                    BootLogger.logAlways("vav_rec usb_wait_timeout file=" + clipName);
                }
            }
        }, "vav-usb-sync-watch");
        t.setDaemon(true);
        t.start();
    }

    private static String readSmallText(File f) {
        if (f == null || !f.isFile()) {
            return "";
        }
        FileInputStream fis = null;
        try {
            fis = new FileInputStream(f);
            byte[] buf = new byte[4096];
            int total = 0;
            while (total < buf.length) {
                int n = fis.read(buf, total, buf.length - total);
                if (n <= 0) {
                    break;
                }
                total += n;
            }
            if (total <= 0) {
                return "";
            }
            return new String(buf, 0, total, Charset.forName("UTF-8"));
        } catch (Throwable ignored) {
            return "";
        } finally {
            if (fis != null) {
                try {
                    fis.close();
                } catch (Throwable ignored) {
                }
            }
        }
    }
}
