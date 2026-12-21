package dev.hkgvav.probe;

import android.content.Context;
import android.hardware.RearCamera;
import android.os.SystemClock;
import java.io.BufferedOutputStream;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * Synchronized 1-minute real-car recording session:
 * - Non-blocking single-slot reusable byte[] handoff from camera/GL thread to writer thread.
 * - Supports both YUV camera frames and RGBA8888 GL FBO frames.
 * - Background HSCAN stream capture + decoded telemetry CSV.
 * - Hard caps on duration and disk size; writes probe_report.txt and .done marker on stop.
 */
public final class ProbeSession implements HscanTelemetry.RawTap, CanSignals.TelemetrySink {
    public static final String ROOT_DIR = "/data/hmgapi/public/vav_probe";
    private static final long TOTAL_BUDGET_BYTES = 120L * 1024L * 1024L;

    public static final class Config {
        public String captureMode = "vav_live_gl";
        public String previewSize = "default";
        public volatile VehicleProfile vehicleProfile = VehicleProfile.NIRO_EV;
        public String canProfileMode = "auto";
        public boolean canAutoDetect = true;
        public boolean cn7StockUi;
        public VehicleProfile learnedCanProfile = null;
        public String layoutMode = "split_1140_640";
        public String overlayLayer = "rear_camera";
        public int cameraLatencyMs = 60;
        public String steerRatioMode = "auto";
        public double effectiveSteerRatio = VavCalibration.STEER_RATIO;
        public boolean steerAutoLearned = false;
        public boolean sasZeroCal = true;
        public double effectiveSasOffsetDeg = 0.0;
        public int wheelDiffWeightPct = 45;
        public double yawOffsetDeg = VavCalibration.DEFAULT_YAW_OFFSET_DEG;
        public double pitchOffsetDeg = VavCalibration.DEFAULT_PITCH_OFFSET_DEG;
        public String previewFormat = "default";
        public boolean liveRearWedge = true;
        public boolean showHudBadge = true;
        public boolean recordVideo = false;
        public boolean autoFallback = true;
        public boolean coldBootPrewarm = true;
        public boolean showReadyNotice = true;
        public boolean debugLogging = false;
        public boolean forceFallbackTest = false;
        public int targetFps = 10;
        public int maxDurationSec = 90;
        public int maxSessionMb = 40;
        public boolean dumpRawFrames = true;
        public boolean enableHscan = true;
    }

    private static volatile String cachedDeviceSummary = "";

    private final Config cfg;
    private final boolean liveMode;
    private final boolean persistSession;
    private volatile int width;
    private volatile int height;
    private volatile int format;
    private volatile int lastReportedGear = -1;
    private final Context appContext;
    private final RearCamera camera;

    private final File sessionDir;
    private final File framesDir;
    private final long t0Ms;
    private final long intervalMs;
    private final long maxDurationMs;
    private final long maxSessionBytes;

    private static final char[] HEX_UPPER = "0123456789ABCDEF".toCharArray();

    private final List<String> events = new ArrayList<String>();
    private final StringBuilder extraDiag = new StringBuilder();
    private final StringBuilder csvSb = new StringBuilder(160);
    private byte[] csvByteBuf = new byte[256];
    private final StringBuilder hudSb = new StringBuilder(128);
    private final CanSignals signals;
    private final CanSignals.Snapshot hudSnap = new CanSignals.Snapshot();
    private final OdometryTracker odometry = new OdometryTracker();
    private final PerfMetrics perf = new PerfMetrics();
    private final HscanTelemetry hscan;
    private final boolean ownsHscan;
    private final long hscanBaseBytes;
    private final long hscanBasePkts;
    private final long hscanBaseBad;
    private final long hscanBaseResyncs;
    private final long hscanBaseRecords;
    private volatile boolean sfRequested;

    private OutputStream framesCsv;
    private OutputStream telemetryCsv;
    private OutputStream hscanBin;

    private final Object slotLock = new Object();
    private byte[] frameSlot;
    private int slotLen;
    private int slotW;
    private int slotH;
    private int slotFmt;
    private long slotTimeMs;
    private long slotSeq;
    private boolean slotReady;
    private Thread writerThread;

    private volatile boolean active;
    private volatile boolean stopped;
    private volatile long rxFrames;
    private volatile long savedFrames;
    private volatile long droppedFrames;
    private volatile long writtenBytes;
    private volatile long lastGrabMs;
    private volatile int liveFused;
    private volatile float liveFps;
    private volatile String activeCallbackKind = "none";
    private volatile boolean fallbackTriggered;
    private volatile int recordingState = RecordingPolicy.REC_STATE_IDLE;
    private volatile long recordingStartUptimeMs;
    private volatile long recordingStateChangedMs;
    private volatile String frame0Summary = "none";
    private volatile String stopReason = "";
    private volatile String systemDiag = "";
    private volatile boolean canIncompatLogged;
    private final Cn7PreviewPolicy cn7Exit = new Cn7PreviewPolicy();
    private boolean loggedCn7Speed;

    boolean canEndCn7Preview(int currentGear, int stock, long now) {
        return cfg.cn7StockUi && cn7Exit.canExit(currentGear, stock, now);
    }

    public ProbeSession(Config cfg, Context ctx, RearCamera cam, int w, int h, int format) throws IOException {
        this(cfg, ctx, cam, w, h, format, null);
    }

    public ProbeSession(Config cfg, Context ctx, RearCamera cam, int w, int h, int format, HscanTelemetry sharedHscan) throws IOException {
        this.cfg = cfg;
        this.liveMode = RearCameraHooks.DEFAULT_CAPTURE_MODE.equals(cfg.captureMode);
        this.persistSession = !this.liveMode || cfg.debugLogging;
        this.appContext = ctx;
        this.camera = cam;
        this.width = w > 0 ? w : 720;
        this.height = h > 0 ? h : 480;
        this.format = format;
        this.signals = new CanSignals(cfg.vehicleProfile, cfg.canAutoDetect);
        if (cfg.learnedCanProfile != null) {
            this.signals.setLearnedCandidate(cfg.learnedCanProfile);
        }
        this.odometry.setVehicleProfile(cfg.vehicleProfile);
        this.odometry.configure(
                cfg.effectiveSteerRatio,
                cfg.effectiveSasOffsetDeg,
                cfg.wheelDiffWeightPct / 100.0);
        this.t0Ms = SystemClock.uptimeMillis();
        this.intervalMs = Math.max(20L, 1000L / Math.max(1, cfg.targetFps));
        this.maxDurationMs = Math.max(10, cfg.maxDurationSec) * 1000L;
        this.maxSessionBytes = Math.max(5, cfg.maxSessionMb) * 1024L * 1024L;

        Runtime rt = Runtime.getRuntime();
        this.perf.initProcessInfo(android.os.Process.myPid(),
                (rt.totalMemory() - rt.freeMemory()) / 1024L,
                rt.maxMemory() / 1024L);

        final File root = new File(ROOT_DIR);
        String stampName = BootLogger.nextSessionDirName(System.currentTimeMillis());
        this.sessionDir = new File(root, stampName);
        this.framesDir = new File(sessionDir, "frames");

        if (this.persistSession) {
            root.mkdirs();
            if (!this.liveMode) {
                enforceDiskBudget(root, TOTAL_BUDGET_BYTES);
            } else {
                Thread trimThread = new Thread(new Runnable() {
                    @Override
                    public void run() {
                        enforceDiskBudget(root, TOTAL_BUDGET_BYTES);
                    }
                }, "vav-disk-trim");
                trimThread.setDaemon(true);
                trimThread.start();
            }

            this.sessionDir.mkdirs();
            chmodWorldReadable(sessionDir);

            if (!this.liveMode) {
                this.framesDir.mkdirs();
                chmodWorldReadable(framesDir);
                this.framesCsv = new BufferedOutputStream(new FileOutputStream(new File(sessionDir, "frames.csv")), 8192);
                this.framesCsv.write("seq,t_ms,width,height,format,raw_len,saved_type,file_name\n".getBytes("US-ASCII"));
                if (cfg.enableHscan) {
                    this.hscanBin = new BufferedOutputStream(new FileOutputStream(new File(sessionDir, "hscan.bin")), 32768);
                }
                this.frameSlot = new byte[Math.max(FrameEncoder.expectedSize(this.width, this.height, this.format), 720 * 480 * 4)];
            }

            this.telemetryCsv = new BufferedOutputStream(new FileOutputStream(new File(sessionDir, "telemetry.csv")), 16384);
            this.telemetryCsv.write("t_ms,fn_hex,gear,whl_fl,whl_fr,whl_rl,whl_rr,sas_deg,sas_spd,ev_spd_kph,brake_bar,pas11_hex,rear_gear_api,gear_byte_raw\n".getBytes("US-ASCII"));
        }
        this.active = true;

        addEvent(String.format(Locale.US,
                "session_start profile=%s mode=%s layout=%s layer=%s lat=%dms sr=%.2f(%s) sasOff=%+.2f wDiff=%d%% yawOff=%+.1f pitchOff=%+.1f coldPre=%s dbg=%s rec=%s fps=%d maxDur=%ds maxSize=%dMB cam=%dx%d fmt=%d",
                cfg.vehicleProfile.id, cfg.captureMode, cfg.layoutMode, cfg.overlayLayer, cfg.cameraLatencyMs,
                cfg.effectiveSteerRatio, cfg.steerRatioMode, cfg.effectiveSasOffsetDeg,
                cfg.wheelDiffWeightPct, cfg.yawOffsetDeg, cfg.pitchOffsetDeg, cfg.coldBootPrewarm,
                cfg.debugLogging, cfg.recordVideo, cfg.targetFps, cfg.maxDurationSec, cfg.maxSessionMb, this.width, this.height, this.format));

        if (!this.liveMode) {
            this.writerThread = new Thread(new Runnable() {
                @Override
                public void run() {
                    writerLoop();
                }
            }, "vav-writer");
            this.writerThread.setPriority(Thread.MIN_PRIORITY + 1);
            this.writerThread.setDaemon(true);
            this.writerThread.start();
        }

        if (cfg.enableHscan) {
            this.signals.setSink(this);
            if (sharedHscan != null) {
                this.hscan = sharedHscan;
                this.ownsHscan = false;
                this.hscanBaseBytes = sharedHscan.bytesRead();
                this.hscanBasePkts = sharedHscan.framer().packets();
                this.hscanBaseBad = sharedHscan.framer().badPackets();
                this.hscanBaseResyncs = sharedHscan.framer().resyncs();
                this.hscanBaseRecords = sharedHscan.framer().records();
                if (!this.liveMode) {
                    this.hscan.setRawTap(this);
                }
                this.hscan.setRecordListener(this.signals);
            } else {
                this.hscan = new HscanTelemetry(this.signals);
                this.ownsHscan = true;
                this.hscanBaseBytes = 0L;
                this.hscanBasePkts = 0L;
                this.hscanBaseBad = 0L;
                this.hscanBaseResyncs = 0L;
                this.hscanBaseRecords = 0L;
                if (!this.liveMode) {
                    this.hscan.setRawTap(this);
                }
                this.hscan.start();
            }
        } else {
            this.hscan = null;
            this.ownsHscan = false;
            this.hscanBaseBytes = 0L;
            this.hscanBasePkts = 0L;
            this.hscanBaseBad = 0L;
            this.hscanBaseResyncs = 0L;
            this.hscanBaseRecords = 0L;
        }

        if (this.persistSession) {
            if (!this.liveMode) {
                Thread diagThread = new Thread(new Runnable() {
                    @Override
                    public void run() {
                        systemDiag = SystemInspector.collect(appContext, camera);
                    }
                }, "vav-diag");
                diagThread.setDaemon(true);
                diagThread.start();
            } else if (cachedDeviceSummary.length() > 0) {
                this.systemDiag = cachedDeviceSummary;
            } else {
                Thread diagOnce = new Thread(new Runnable() {
                    @Override
                    public void run() {
                        if (cachedDeviceSummary.length() == 0) {
                            cachedDeviceSummary = SystemInspector.collect(appContext, null);
                        }
                        systemDiag = cachedDeviceSummary;
                    }
                }, "vav-dev-diag");
                diagOnce.setDaemon(true);
                diagOnce.start();
            }
        }
    }

    public Config config() {
        return cfg;
    }

    public OdometryTracker odometry() {
        return odometry;
    }

    public PerfMetrics perf() {
        return perf;
    }

    public boolean isPersistSession() {
        return persistSession;
    }

    public long durationMs() {
        return Math.max(1L, SystemClock.uptimeMillis() - t0Ms);
    }

    public int width() {
        return width;
    }

    public int height() {
        return height;
    }

    public int format() {
        return format;
    }

    public void requestSurfaceFlingerDumpAsync() {
        if (!persistSession || sfRequested) return;
        sfRequested = true;
        Thread t = new Thread(new Runnable() {
            @Override
            public void run() {
                String res = SystemInspector.captureSurfaceFlinger(new File(sessionDir, "surfaceflinger.txt"));
                perf.setSfStatus(res);
                if ("empty".equals(res) || res.startsWith("err:")) {
                    try {
                        File req = new File(ROOT_DIR, ".sf_req");
                        FileOutputStream fos = new FileOutputStream(req, false);
                        try {
                            fos.write((sessionDir.getAbsolutePath() + "\n").getBytes("UTF-8"));
                        } finally {
                            fos.close();
                        }
                        chmodWorldReadable(req);
                        perf.setSfStatus("root_req");
                    } catch (Throwable ignored) {
                    }
                }
            }
        }, "vav-sf-dump");
        t.setPriority(Thread.MIN_PRIORITY);
        t.setDaemon(true);
        t.start();
    }

    public void onLiveGlFrame(long avail, int fused, float fps) {
        this.rxFrames = avail;
        this.liveFused = fused;
        this.liveFps = fps;
    }

    public File sessionDir() {
        return sessionDir;
    }

    public boolean isActive() {
        return active && !stopped;
    }

    public long rxFrames() {
        return rxFrames;
    }

    public long savedFrames() {
        return savedFrames;
    }

    public void updateCameraFormat(int w, int h, int fmt) {
        if (w > 0) this.width = w;
        if (h > 0) this.height = h;
        this.format = fmt;
        addEvent(String.format(Locale.US, "camera_format_updated %dx%d fmt=%d", this.width, this.height, this.format));
    }

    public void appendExtraDiag(String text) {
        if (text == null || text.length() == 0) return;
        synchronized (extraDiag) {
            if (extraDiag.length() < 16384) {
                extraDiag.append(text);
                if (!text.endsWith("\n")) extraDiag.append('\n');
            }
        }
    }

    public void setSystemDiagSnapshot(String diag) {
        if (diag != null && diag.length() > 0) {
            this.systemDiag = diag;
        }
    }

    public void setActiveCallbackKind(String kind) {
        this.activeCallbackKind = kind;
    }

    public void markFallbackTriggered() {
        this.fallbackTriggered = true;
        this.perf.markFallbackTriggered();
    }

    public void setRecordingState(int state) {
        long now = SystemClock.uptimeMillis();
        this.recordingState = state;
        this.recordingStateChangedMs = now;
        if (state == RecordingPolicy.REC_STATE_RECORDING) {
            this.recordingStartUptimeMs = now;
        }
    }

    public void setRecordingActive(boolean active) {
        if (active) {
            setRecordingState(RecordingPolicy.REC_STATE_RECORDING);
        } else if (this.recordingState == RecordingPolicy.REC_STATE_RECORDING) {
            setRecordingState(RecordingPolicy.REC_STATE_IDLE);
        }
    }

    public boolean isRecordingActive() {
        return recordingState == RecordingPolicy.REC_STATE_RECORDING;
    }

    public int recordingState() {
        return recordingState;
    }

    public long recordingStartUptimeMs() {
        return recordingStartUptimeMs;
    }

    public long recordingStateChangedMs() {
        return recordingStateChangedMs;
    }

    public Context appContext() {
        return appContext;
    }

    public synchronized void dumpLogcatNow(String label) {
        if (!persistSession) {
            addEvent("logcat_dump(" + label + ") skipped_debug_off");
            return;
        }
        File lf = new File(sessionDir, "cam_logcat.txt");
        String status = SystemInspector.dumpCameraLogcat(lf, label);
        addEvent("logcat_dump(" + label + ") " + status);
        chmodWorldReadable(lf);
    }

    public void addEvent(String msg) {
        long dt = SystemClock.uptimeMillis() - t0Ms;
        synchronized (events) {
            if (events.size() < 250) {
                events.add(String.format(Locale.US, "[+%7d ms] %s", dt, msg));
            }
        }
    }

    public String hudLine() {
        signals.snapshotInto(hudSnap);
        CanSignals.Snapshot s = hudSnap;
        synchronized (hudSb) {
            hudSb.setLength(0);
            if (odometry.isCanIncompatible()) {
                if (liveMode && !fallbackTriggered) {
                    int rSt = recordingState;
                    if (rSt == RecordingPolicy.REC_STATE_RECORDING) hudSb.append("REC | ");
                    else if (rSt == RecordingPolicy.REC_STATE_SAVING) hudSb.append("SAVE | ");
                    else if (rSt == RecordingPolicy.REC_STATE_SAVED) hudSb.append("USB.. | ");
                    hudSb.append("VAV 0.5.24 | A:");
                    appendFixed(hudSb, perf.liveArrFps(), 0);
                    hudSb.append(" R:");
                    appendFixed(hudSb, perf.liveRenFps(), 0);
                    hudSb.append(" D:").append(perf.camDrops())
                         .append(" | CAN UNSUPPORTED (WHL ERR)");
                    return hudSb.toString();
                }
                hudSb.append("VAV 0.5.24 ").append(shortModeTag())
                     .append(" | RX:").append(rxFrames)
                     .append(" SAVE:").append(savedFrames)
                     .append(" | CAN UNSUPPORTED (WHL ERR)");
                return hudSb.toString();
            }
            double kph = Double.isNaN(s.whlRl) || Double.isNaN(s.whlRr)
                    ? 0.0
                    : 0.5 * (s.whlRl + s.whlRr);
            if (liveMode && !fallbackTriggered) {
                int rSt = recordingState;
                if (rSt == RecordingPolicy.REC_STATE_RECORDING) hudSb.append("REC | ");
                else if (rSt == RecordingPolicy.REC_STATE_SAVING) hudSb.append("SAVE | ");
                else if (rSt == RecordingPolicy.REC_STATE_SAVED) hudSb.append("USB.. | ");
                hudSb.append("VAV 0.5.24 | A:");
                appendFixed(hudSb, perf.liveArrFps(), 0);
                hudSb.append(" R:");
                appendFixed(hudSb, perf.liveRenFps(), 0);
                hudSb.append(" D:").append(perf.camDrops())
                     .append(" | F:");
                appendFixed(hudSb, perf.lastFuseP95Ms(), 0);
                hudSb.append(" N:");
                appendFixed(hudSb, perf.lastNonFuseP95Ms(), 0);
                hudSb.append("ms | G:");
                appendGearTag(hudSb, s.gear);
                hudSb.append(' ');
                appendFixed(hudSb, kph, 1);
                hudSb.append(" | SR:");
                appendFixed(hudSb, cfg.effectiveSteerRatio, 1);
                if ("auto".equalsIgnoreCase(cfg.steerRatioMode)) {
                    hudSb.append(cfg.steerAutoLearned ? 'a' : '*');
                }
                return hudSb.toString();
            }
            hudSb.append("VAV 0.5.24 ").append(shortModeTag())
                 .append(" | RX:").append(rxFrames)
                 .append(" SAVE:").append(savedFrames)
                 .append(" | G:");
            appendGearTag(hudSb, s.gear);
            hudSb.append(' ');
            appendFixed(hudSb, kph, 2);
            hudSb.append("kph | SAS:");
            if (Double.isNaN(s.sasDeg) || Double.isInfinite(s.sasDeg)) {
                hudSb.append("---");
            } else {
                long rounded = Math.round(s.sasDeg);
                if (rounded >= 0L) hudSb.append('+');
                hudSb.append(rounded);
            }
            hudSb.append("deg");
            return hudSb.toString();
        }
    }

    private static void appendGearTag(StringBuilder sb, int gear) {
        switch (gear) {
            case 0: sb.append('P'); break;
            case 5: sb.append('D'); break;
            case 6: sb.append('N'); break;
            case 7: sb.append('R'); break;
            default: sb.append(gear < 0 ? "-" : String.valueOf(gear)); break;
        }
    }

    private String shortModeTag() {
        if (fallbackTriggered) return "FB";
        if ("vav_live_gl".equals(cfg.captureMode)) return "VAV";
        if ("rearcam_id1_gl".equals(cfg.captureMode)) return "ID1";
        if ("rearcam_id2_gl".equals(cfg.captureMode)) return "ID2";
        if ("camera_api_replace".equals(cfg.captureMode)) return "CAM0";
        if ("camera_id1_replace".equals(cfg.captureMode)) return "CAM1";
        return "TEL";
    }

    /**
     * Called on camera binder/event thread for YUV frames. Never allocates, never blocks.
     */
    public void onCameraFrame(byte[] data) {
        submitFrame(data, data == null ? 0 : data.length, width, height, format);
    }

    /**
     * Called on GL thread for RGBA8888 FBO readback frames.
     */
    public void onRgbaFrame(byte[] rgba, int w, int h) {
        int len = rgba == null ? 0 : Math.min(rgba.length, w * h * 4);
        submitFrame(rgba, len, w, h, FrameEncoder.FORMAT_RGBA8888);
    }

    private void submitFrame(byte[] data, int len, int w, int h, int fmt) {
        if (!active || stopped || data == null || len <= 0) {
            return;
        }
        long now = SystemClock.uptimeMillis();
        long seq = rxFrames++;
        if (seq == 0) {
            frame0Summary = FrameEncoder.summarizeBuffer(data, len);
            addEvent("first_frame " + frame0Summary);
        }
        if (now - t0Ms >= maxDurationMs) {
            requestAsyncStop("max_duration");
            return;
        }
        if (writtenBytes >= maxSessionBytes) {
            requestAsyncStop("max_size");
            return;
        }
        if (now - lastGrabMs < intervalMs) {
            return;
        }
        synchronized (slotLock) {
            if (slotReady) {
                droppedFrames++;
                return;
            }
            if (len > frameSlot.length) {
                frameSlot = new byte[len];
            }
            System.arraycopy(data, 0, frameSlot, 0, len);
            slotLen = len;
            slotW = w;
            slotH = h;
            slotFmt = fmt;
            slotTimeMs = now - t0Ms;
            slotSeq = seq;
            slotReady = true;
            lastGrabMs = now;
            slotLock.notifyAll();
        }
    }

    private void requestAsyncStop(final String reason) {
        if (stopped) return;
        Thread t = new Thread(new Runnable() {
            @Override
            public void run() {
                stop(reason);
            }
        }, "vav-stop");
        t.setDaemon(true);
        t.start();
    }

    private void writerLoop() {
        ByteArrayOutputStream jpegBuf = new ByteArrayOutputStream(65536);
        byte[] localBuf = new byte[frameSlot.length];
        while (active || slotReady) {
            int len;
            int w;
            int h;
            int fmt;
            long tMs;
            long seq;
            synchronized (slotLock) {
                while (!slotReady && active) {
                    try {
                        slotLock.wait(250);
                    } catch (InterruptedException ignored) {
                        if (!active) break;
                    }
                }
                if (!slotReady) {
                    continue;
                }
                if (localBuf.length < slotLen) {
                    localBuf = new byte[slotLen];
                }
                System.arraycopy(frameSlot, 0, localBuf, 0, slotLen);
                len = slotLen;
                w = slotW;
                h = slotH;
                fmt = slotFmt;
                tMs = slotTimeMs;
                seq = slotSeq;
                slotReady = false;
            }
            processAndWriteFrame(seq, tMs, localBuf, len, w, h, fmt, jpegBuf);
        }
    }

    private void processAndWriteFrame(long seq, long tMs, byte[] buf, int len, int w, int h, int fmt, ByteArrayOutputStream jpegBuf) {
        if (stopped) return;
        try {
            long savedIdx = savedFrames;
            if (cfg.dumpRawFrames && savedIdx < 3) {
                String rawName = String.format(Locale.US, "raw_%04d.bin", savedIdx);
                File rf = new File(framesDir, rawName);
                FileOutputStream fos = new FileOutputStream(rf);
                fos.write(buf, 0, len);
                fos.close();
                chmodWorldReadable(rf);
                writtenBytes += len;
            }

            jpegBuf.reset();
            boolean isJpg = FrameEncoder.encodeJpeg(buf, len, w, h, fmt, 75, jpegBuf);
            String outName;
            String savedType;
            byte[] outBytes;
            int outLen;
            if (isJpg && jpegBuf.size() > 0) {
                outName = String.format(Locale.US, "f_%05d_%06d.jpg", savedIdx, tMs);
                savedType = "jpg";
                outBytes = jpegBuf.toByteArray();
                outLen = outBytes.length;
            } else {
                outName = String.format(Locale.US, "f_%05d_%06d.raw", savedIdx, tMs);
                savedType = "raw";
                outBytes = buf;
                outLen = len;
            }
            File outFile = new File(framesDir, outName);
            FileOutputStream fos = new FileOutputStream(outFile);
            fos.write(outBytes, 0, outLen);
            fos.close();
            chmodWorldReadable(outFile);
            writtenBytes += outLen;

            String line = String.format(Locale.US, "%d,%d,%d,%d,%d,%d,%s,%s\n",
                    seq, tMs, w, h, fmt, len, savedType, outName);
            synchronized (this) {
                if (framesCsv != null) {
                    byte[] lb = line.getBytes("US-ASCII");
                    framesCsv.write(lb);
                    writtenBytes += lb.length;
                }
            }
            savedFrames++;
        } catch (Throwable t) {
            addEvent("frame_write_err: " + t);
        }
    }

    @Override
    public void onChunk(byte[] buf, int off, int len, long tMs) {
        if (!active || stopped) return;
        long dt = tMs - t0Ms;
        if (dt >= maxDurationMs) {
            requestAsyncStop("max_duration");
            return;
        }
        if (writtenBytes >= maxSessionBytes) {
            requestAsyncStop("max_size");
            return;
        }
        synchronized (this) {
            if (hscanBin == null || stopped) return;
            try {
                byte[] hdr = new byte[12];
                for (int i = 0; i < 8; i++) hdr[i] = (byte) (dt >>> (8 * i));
                for (int i = 0; i < 4; i++) hdr[8 + i] = (byte) (len >>> (8 * i));
                hscanBin.write(hdr);
                hscanBin.write(buf, off, len);
                writtenBytes += 12 + len;
            } catch (IOException e) {
                addEvent("hscan_bin_err: " + e.getMessage());
            }
        }
    }

    @Override
    public void onRelevantRecord(int fn, CanSignals.Snapshot s, long tMs) {
        if (!active || stopped) return;
        VehicleProfile sigProf = signals.profile();
        if (!sigProf.id.equals(cfg.vehicleProfile.id)) {
            VehicleProfile effProf = CalibrationOverride.loadCached(sigProf);
            cfg.vehicleProfile = effProf;
            odometry.setVehicleProfile(effProf);
            if ("auto".equalsIgnoreCase(cfg.steerRatioMode) && !cfg.steerAutoLearned) {
                cfg.effectiveSteerRatio = effProf.defaultSteerRatio;
            }
            if (hscan != null) {
                hscan.setVehicleProfile(effProf);
            }
            RearCameraHooks.notifyAutoProfileDetected(sigProf);
            addEvent("can_profile_switched=" + effProf.id + (effProf.isOverride ? "(override)" : ""));
        }
        odometry.onTelemetry(fn, s, tMs);
        if (odometry.isCanIncompatible() && !canIncompatLogged) {
            canIncompatLogged = true;
            addEvent("can_incompatible invalid_whl=" + odometry.invalidWhlCount());
            RearCameraHooks.logBoot("CAN incompatible detected (WHL_SPD11 out of range); odometry frozen");
        }
        if (liveMode && fn == CanSignals.FN_VCU1 && s.gear >= 0 && s.gear != lastReportedGear) {
            lastReportedGear = s.gear;
            SplitScreenGuard.onGearChanged(s.gear);
        }
        int rearGear = -1;
        if (fn == CanSignals.FN_VCU1 && (persistSession || cfg.cn7StockUi)) {
            try {
                rearGear = RearCamera.getGearStatus();
            } catch (Throwable ignored) {
            }
        }
        if (cfg.cn7StockUi && liveMode && VehicleProfile.CN7.matchesCanMap(sigProf)) {
            if (fn == CanSignals.FN_VCU1) cn7Exit.gear(s.gear, rearGear, tMs);
            if (fn == CanSignals.FN_WHL_SPD11 && cn7Exit.wheels(s, tMs)) {
                if (!loggedCn7Speed) {
                    loggedCn7Speed = true;
                    addEvent("cn7_drive_threshold gear=D avg_kph="
                            + (s.whlFl + s.whlFr + s.whlRl + s.whlRr) * 0.25);
                }
                RearCameraHooks.checkCn7Exit(this);
            }
        }
        if (!persistSession || (liveMode && writtenBytes > 4L * 1024L * 1024L)) return;
        long dt = tMs - t0Ms;
        int wireFn = (s.rawFn >= 0) ? s.rawFn : fn;
        synchronized (this) {
            if (telemetryCsv == null || stopped) return;
            csvSb.setLength(0);
            formatTelemetryCsvRow(csvSb, dt, wireFn, s, rearGear);
            int len = csvSb.length();
            if (len > csvByteBuf.length) {
                csvByteBuf = new byte[len];
            }
            for (int i = 0; i < len; i++) {
                char ch = csvSb.charAt(i);
                csvByteBuf[i] = (ch < 0x80) ? (byte) ch : (byte) '?';
            }
            try {
                telemetryCsv.write(csvByteBuf, 0, len);
                writtenBytes += len;
            } catch (IOException e) {
                addEvent("telemetry_csv_err: " + e.getMessage());
            }
        }
    }

    static void formatTelemetryCsvRow(StringBuilder sb, long dtMs, int wireFn, CanSignals.Snapshot s, int rearGear) {
        sb.append(dtMs).append(",0x");
        appendHex2(sb, wireFn);
        sb.append(',').append(s.gear).append(',');
        appendFixed(sb, s.whlFl, 3);
        sb.append(',');
        appendFixed(sb, s.whlFr, 3);
        sb.append(',');
        appendFixed(sb, s.whlRl, 3);
        sb.append(',');
        appendFixed(sb, s.whlRr, 3);
        sb.append(',');
        appendFixed(sb, s.sasDeg, 1);
        sb.append(',').append(s.sasSpd).append(',');
        appendFixed(sb, s.evSpeedKph, 1);
        sb.append(',');
        appendFixed(sb, s.brakeBar, 1);
        sb.append(',').append(s.pas11Hex != null ? s.pas11Hex : "").append(',').append(rearGear).append(',');
        if (s.rawGearByte >= 0) {
            sb.append("0x");
            appendHex2(sb, s.rawGearByte);
        }
        sb.append('\n');
    }

    static void appendHex2(StringBuilder sb, int v) {
        if (v >= 0 && v <= 0xFF) {
            sb.append(HEX_UPPER[(v >>> 4) & 0xF]).append(HEX_UPPER[v & 0xF]);
        } else {
            sb.append(Integer.toHexString(v).toUpperCase(Locale.US));
        }
    }

    static void appendFixed(StringBuilder sb, double v, int decimals) {
        if (Double.isNaN(v) || Double.isInfinite(v)) {
            return;
        }
        long scale = 1L;
        for (int i = 0; i < decimals; i++) {
            scale *= 10L;
        }
        long scaled = Math.round(Math.abs(v) * scale);
        if (v < 0.0 && scaled > 0L) {
            sb.append('-');
        }
        long intPart = scaled / scale;
        long fracPart = scaled % scale;
        sb.append(intPart);
        if (decimals > 0) {
            sb.append('.');
            for (long div = scale / 10L; div > 1L && fracPart < div; div /= 10L) {
                sb.append('0');
            }
            sb.append(fracPart);
        }
    }

    public void stop(String reason) {
        synchronized (this) {
            if (stopped) return;
            stopped = true;
            active = false;
            stopReason = reason == null ? "stop" : reason;
            addEvent("session_stop reason=" + stopReason);
        }

        if (hscan != null) {
            hscan.setRawTap(null);
            hscan.setRecordListener(null);
            if (ownsHscan) {
                hscan.stop();
            }
        }
        Runtime rt = Runtime.getRuntime();
        perf.setHeapEndKb((rt.totalMemory() - rt.freeMemory()) / 1024L);
        if (!persistSession) {
            return;
        }
        if (liveMode) {
            Thread closeTask = new Thread(new Runnable() {
                @Override
                public void run() {
                    synchronized (ProbeSession.this) {
                        closeQuietly(framesCsv);
                        closeQuietly(telemetryCsv);
                        closeQuietly(hscanBin);
                        framesCsv = null;
                        telemetryCsv = null;
                        hscanBin = null;
                    }
                    if (fallbackTriggered) {
                        dumpLogcatNow("session_stop");
                    }
                    writeReport();
                    markDone();
                }
            }, "vav-sess-close");
            closeTask.setDaemon(true);
            closeTask.start();
            return;
        }

        synchronized (slotLock) {
            slotLock.notifyAll();
        }
        if (writerThread != null) {
            try {
                writerThread.join(1500);
            } catch (InterruptedException ignored) {
            }
        }

        synchronized (this) {
            closeQuietly(framesCsv);
            closeQuietly(telemetryCsv);
            closeQuietly(hscanBin);
            framesCsv = null;
            telemetryCsv = null;
            hscanBin = null;
        }

        dumpLogcatNow("session_stop");
        writeReport();
        markDone();
    }

    private void markDone() {
        try {
            File done = new File(sessionDir, ".done");
            FileOutputStream fos = new FileOutputStream(done);
            fos.write((stopReason + "\n").getBytes("US-ASCII"));
            fos.close();
            chmodWorldReadable(done);
        } catch (IOException ignored) {
        }
    }

    private void writeReport() {
        long durMs = Math.max(1L, SystemClock.uptimeMillis() - t0Ms);
        double actualFps = (savedFrames * 1000.0) / durMs;
        double rxFps = (rxFrames * 1000.0) / durMs;

        StringBuilder sb = new StringBuilder();
        sb.append("=== HKG Virtual Around View v0.5.24 Report ===\n");
        sb.append("vehicle_profile=").append(cfg.vehicleProfile.id)
                .append(" (").append(cfg.vehicleProfile.displayName).append(")")
                .append(" cal_override=").append(cfg.vehicleProfile.isOverride ? "active" : "none")
                .append('\n');
        VehicleProfile vp = cfg.vehicleProfile;
        sb.append(String.format(Locale.US, "gear_map=0x%02X byte=%d shift=%d P/R/N/D=%d/%d/%d/%d learned=%s\n",
                vp.fnGear, vp.gearByteIndex, vp.gearBitShift, vp.gearValP, vp.gearValR,
                vp.gearValN, vp.gearValD, vp.isLearned));
        sb.append("session_dir=").append(sessionDir.getAbsolutePath()).append('\n');
        sb.append(String.format(Locale.US, "duration_ms=%d stop_reason=%s\n", durMs, stopReason));
        sb.append(String.format(Locale.US,
                "capture_mode=%s active_cb=%s fallback_triggered=%s\n",
                cfg.captureMode, activeCallbackKind, fallbackTriggered));
        sb.append(String.format(Locale.US,
                "camera_config=%dx%d format=%d target_fps=%d live_fps=%.1f live_fused=%d\n",
                width, height, format, cfg.targetFps, liveFps, liveFused));
        sb.append(String.format(Locale.US,
                "frames rx=%d (%.2f fps) saved=%d (%.2f fps) dropped=%d written_kb=%d\n",
                rxFrames, rxFps, savedFrames, actualFps, droppedFrames, writtenBytes / 1024L));
        sb.append("frame0_summary=").append(frame0Summary).append('\n');

        sb.append('\n').append(perf.reportSection(durMs));

        sb.append("\n=== HSCAN Telemetry Summary ===\n");
        if (hscan != null) {
            sb.append(String.format(Locale.US,
                    "connected=%s connects=%d bytes=%d packets=%d bad=%d resyncs=%d records=%d err=%s\n",
                    hscan.isConnected(), hscan.connects(),
                    Math.max(0L, hscan.bytesRead() - hscanBaseBytes),
                    Math.max(0L, hscan.framer().packets() - hscanBasePkts),
                    Math.max(0L, hscan.framer().badPackets() - hscanBaseBad),
                    Math.max(0L, hscan.framer().resyncs() - hscanBaseResyncs),
                    Math.max(0L, hscan.framer().records() - hscanBaseRecords),
                    hscan.lastError()));
        } else {
            sb.append("enable_hscan=false\n");
        }
        sb.append(signals.summaryText());
        sb.append(String.format(Locale.US,
                "odometry_can_incompatible=%s valid_whl=%d invalid_whl=%d\n",
                odometry.isCanIncompatible(), odometry.validWhlCount(), odometry.invalidWhlCount()));

        sb.append("\n=== Lifecycle Events ===\n");
        synchronized (events) {
            for (int i = 0; i < events.size(); i++) {
                sb.append(events.get(i)).append('\n');
            }
        }

        sb.append("\n").append(systemDiag.length() > 0 ? systemDiag : SystemInspector.collect(appContext, liveMode ? null : camera));
        synchronized (extraDiag) {
            if (extraDiag.length() > 0) {
                sb.append(extraDiag);
            }
        }

        try {
            File rf = new File(sessionDir, "probe_report.txt");
            FileOutputStream fos = new FileOutputStream(rf);
            fos.write(sb.toString().getBytes("UTF-8"));
            fos.close();
            chmodWorldReadable(rf);
        } catch (IOException ignored) {
        }
        chmodWorldReadable(new File(sessionDir, "frames.csv"));
        chmodWorldReadable(new File(sessionDir, "telemetry.csv"));
        chmodWorldReadable(new File(sessionDir, "hscan.bin"));
    }

    private static void closeQuietly(OutputStream os) {
        if (os == null) return;
        try {
            os.flush();
        } catch (IOException ignored) {
        }
        try {
            os.close();
        } catch (IOException ignored) {
        }
    }

    private static void chmodWorldReadable(File f) {
        if (f != null && f.exists()) {
            f.setReadable(true, false);
            if (f.isDirectory()) {
                f.setExecutable(true, false);
            }
        }
    }

    private static void enforceDiskBudget(File root, long maxBytes) {
        File[] children = root.listFiles();
        if (children == null) return;
        List<File> sessions = new ArrayList<File>();
        long total = 0;
        for (int i = 0; i < children.length; i++) {
            File c = children[i];
            if (c.isDirectory() && c.getName().startsWith("session-")) {
                sessions.add(c);
                total += dirSize(c);
            }
        }
        if (total <= maxBytes || sessions.size() <= 1) return;
        Collections.sort(sessions, new Comparator<File>() {
            @Override
            public int compare(File a, File b) {
                return a.getName().compareTo(b.getName());
            }
        });
        for (int i = 0; i < sessions.size() - 1 && total > maxBytes; i++) {
            File old = sessions.get(i);
            long sz = dirSize(old);
            deleteTree(old);
            total -= sz;
        }
    }

    private static long dirSize(File f) {
        if (f == null || !f.exists()) return 0;
        if (f.isFile()) return f.length();
        File[] list = f.listFiles();
        if (list == null) return 0;
        long sum = 0;
        for (int i = 0; i < list.length; i++) {
            sum += dirSize(list[i]);
        }
        return sum;
    }

    private static void deleteTree(File f) {
        if (f == null || !f.exists()) return;
        if (f.isDirectory()) {
            File[] list = f.listFiles();
            if (list != null) {
                for (int i = 0; i < list.length; i++) {
                    deleteTree(list[i]);
                }
            }
        }
        f.delete();
    }
}
