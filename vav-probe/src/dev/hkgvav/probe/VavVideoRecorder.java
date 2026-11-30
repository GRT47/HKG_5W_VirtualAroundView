package dev.hkgvav.probe;

import android.media.MediaCodec;
import android.media.MediaCodecInfo;
import android.media.MediaCodecList;
import android.media.MediaFormat;
import android.media.MediaMuxer;
import android.os.Process;
import android.os.SystemClock;
import java.io.File;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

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
    private static final long VENC_WAIT_TIMEOUT_MS = 1500L;
    private static final long EOS_WAIT_TIMEOUT_MS = 1800L;

    private static final Object VENC_LOCK = new Object();
    private static boolean vencBusy;
    private static boolean loggedCodecsOnce;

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

    /**
     * Allocates MediaCodec (byte-buffer YUV420) + MediaMuxer on a background worker thread;
     * never blocks reverse entry. Returns null if encoder initialization fails.
     */
    public static VavVideoRecorder createAndPrepare(ProbeSession session) {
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

            int[][] profiles = new int[][] {
                    { RecordingPolicy.DEFAULT_WIDTH, RecordingPolicy.DEFAULT_HEIGHT, RecordingPolicy.DEFAULT_BITRATE },
                    { RecordingPolicy.FALLBACK_WIDTH, RecordingPolicy.FALLBACK_HEIGHT, RecordingPolicy.FALLBACK_BITRATE }
            };

            StringBuilder errs = new StringBuilder();
            for (int c = 0; c < candidates.size() && codec == null; c++) {
                CodecCandidate cand = candidates.get(c);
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

                            this.codec = mc;
                            this.width = w;
                            this.height = h;
                            this.colorFormat = colorFmt;
                            this.semiPlanar = (colorFmt == FMT_NV12);
                            this.codecName = cand.name;
                        } catch (Throwable t) {
                            if (errs.length() < 400) {
                                if (errs.length() > 0) errs.append("; ");
                                errs.append(cand.name).append('@').append(w).append('x').append(h)
                                        .append("/fmt").append(colorFmt).append('(').append(stage).append("):")
                                        .append(t.getClass().getSimpleName());
                                if (t.getMessage() != null) {
                                    errs.append('[').append(t.getMessage()).append(']');
                                }
                            }
                            if (mc != null) {
                                try { mc.release(); } catch (Throwable ignored) {}
                            }
                        }
                    }
                }
            }

            if (this.codec == null) {
                BootLogger.logAlways("vav_rec open_err: " + errs);
                session.addEvent("vav_rec_open_err");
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
                    "vav_rec start file=%s codec=%s %dx%d@%dfps fmt=%d",
                    finalFile.getName(), codecName, width, height, RecordingPolicy.DEFAULT_FPS, colorFormat);
            BootLogger.logAlways(startMsg);
            session.addEvent(startMsg);
            return true;
        } catch (Throwable t) {
            BootLogger.logAlways("vav_rec prepare err: " + t);
            session.addEvent("vav_rec_prepare_err=" + t);
            cleanupFailedPrepare();
            return false;
        } finally {
            if (!handoffToWorker) {
                synchronized (VENC_LOCK) {
                    vencBusy = false;
                    VENC_LOCK.notifyAll();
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

    /**
     * Checks pacing interval AND ensures the background encoder slot is empty so the GL thread
     * skips FBO render + glReadPixels whenever the software encoder is still busy.
     */
    public boolean shouldAcceptFrame(long nowNs) {
        if (!running || stopping) {
            return false;
        }
        if (lastSubmitNs >= 0L && (nowNs - lastSubmitNs) < RecordingPolicy.MIN_FRAME_INTERVAL_NS) {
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
        MediaCodec.BufferInfo info = new MediaCodec.BufferInfo();
        ByteBuffer[] inBufs;
        ByteBuffer[] outBufs;

        try {
            inBufs = codec.getInputBuffers();
            outBufs = codec.getOutputBuffers();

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
                    int inIdx = codec.dequeueInputBuffer(IN_DEQUEUE_TIMEOUT_US);
                    if (inIdx >= 0) {
                        ByteBuffer inBuf = inBufs[inIdx];
                        inBuf.clear();
                        if (inBuf.capacity() >= yuvBuf.length) {
                            inBuf.put(yuvBuf);
                            codec.queueInputBuffer(inIdx, 0, yuvBuf.length, framePtsUs, 0);
                        } else {
                            codec.queueInputBuffer(inIdx, 0, 0, framePtsUs, 0);
                            muxerOk = false;
                            errDetail = "inbuf_small:" + inBuf.capacity();
                            break;
                        }
                    }
                }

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
                boolean eosQueued = false;
                for (int attempt = 0; attempt < 4 && !eosQueued; attempt++) {
                    int inIdx = codec.dequeueInputBuffer(200_000L);
                    if (inIdx >= 0) {
                        ByteBuffer inBuf = inBufs[inIdx];
                        inBuf.clear();
                        long eosPts = Math.max(0L, lastSubmitPtsUs);
                        codec.queueInputBuffer(inIdx, 0, 0, eosPts, MediaCodec.BUFFER_FLAG_END_OF_STREAM);
                        eosQueued = true;
                    }
                }
                if (eosQueued) {
                    if (eosDeadlineMs <= 0L) {
                        eosDeadlineMs = SystemClock.uptimeMillis() + EOS_WAIT_TIMEOUT_MS;
                    }
                    while (SystemClock.uptimeMillis() < eosDeadlineMs) {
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
                } else {
                    errDetail = "eos_in_timeout";
                }
            }
        } catch (Throwable t) {
            muxerOk = false;
            errDetail = "loop:" + t;
        } finally {
            running = false;
            stopping = true;

            if (muxer != null) {
                if (muxerStarted) {
                    try {
                        muxer.stop();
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

            session.setRecordingActive(false);

            long partBytes = partFile.exists() ? partFile.length() : 0L;
            if (muxerOk && !aborted && RecordingPolicy.shouldKeepClip(encodedFrames, partBytes)) {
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
                String msg = String.format(Locale.US,
                        "vav_rec saved file=%s frames=%d sub=%d skip=%d bytes=%d codec=%s fmt=%d",
                        out.getName(), encodedFrames, submittedFrames, skippedBusyFrames,
                        finalBytes, codecName, colorFormat);
                BootLogger.logAlways(msg);
                session.addEvent(msg);
            } else {
                if (partFile.exists()) {
                    partFile.delete();
                }
                String msg = String.format(Locale.US,
                        "vav_rec discarded file=%s frames=%d sub=%d skip=%d bytes=%d ok=%s abort=%s codec=%s fmt=%d err=%s",
                        finalFile.getName(), encodedFrames, submittedFrames, skippedBusyFrames,
                        partBytes, muxerOk, aborted, codecName, colorFormat, errDetail);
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
                res.outBufs = codec.getOutputBuffers();
                continue;
            }
            if (idx == MediaCodec.INFO_OUTPUT_FORMAT_CHANGED) {
                if (!muxerStarted) {
                    MediaFormat outFmt = codec.getOutputFormat();
                    trackIndex = muxer.addTrack(outFmt);
                    muxer.start();
                    muxerStarted = true;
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

                if (!isConfig && buf != null && info.size > 0 && muxerStarted) {
                    long clampedUs = RecordingPolicy.clampMonotonicUs(info.presentationTimeUs, lastMuxPtsUs);
                    lastMuxPtsUs = clampedUs;
                    info.presentationTimeUs = clampedUs;
                    buf.position(info.offset);
                    buf.limit(info.offset + info.size);
                    muxer.writeSampleData(trackIndex, buf, info);
                    encodedFrames++;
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
}
