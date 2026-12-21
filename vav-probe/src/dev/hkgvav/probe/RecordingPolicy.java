package dev.hkgvav.probe;

import java.io.File;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Pure-Java video recording constants, monotonic PTS helpers, clip naming,
 * dual-resolution layout math, and local retention pruning for VAV .mp4 clips.
 * Contains zero android.* dependencies so HostTests verifies it on the host JVM.
 */
public final class RecordingPolicy {
    public static final String RECORDINGS_SUBDIR = "recordings";
    public static final long LOCAL_CAP_BYTES = 120L * 1024L * 1024L;
    public static final int LOCAL_MAX_FILES = 20;
    public static final long STALE_PART_AGE_MS = 10L * 60L * 1000L;

    public static final int DEFAULT_WIDTH = 640;
    public static final int DEFAULT_HEIGHT = 256;
    public static final int DEFAULT_BITRATE = 1_200_000;

    public static final int FALLBACK_WIDTH = 480;
    public static final int FALLBACK_HEIGHT = 192;
    public static final int FALLBACK_BITRATE = 500_000;

    // KitKat SoftAVCEncoder (OMX.google.h264.encoder) caps ConversionTable at AVC_LEVEL2 (396 MBs)
    // and overflows its bitstream output buffer (-27) at high bitrates on complex scenes.
    public static final int SW_AVC_MAX_MACROBLOCKS = 396;
    public static final int SW_PRIMARY_WIDTH = 512;
    public static final int SW_PRIMARY_HEIGHT = 192;
    public static final int SW_PRIMARY_BITRATE = 550_000;
    public static final int SW_SAFE_WIDTH = 352;
    public static final int SW_SAFE_HEIGHT = 144;
    public static final int SW_SAFE_BITRATE = 360_000;
    public static final int SW_MIN_WIDTH = 320;
    public static final int SW_MIN_HEIGHT = 128;
    public static final int SW_MIN_BITRATE = 280_000;

    public static final int DEFAULT_FPS = 10;
    public static final int I_FRAME_INTERVAL_SEC = 2;
    public static final long MIN_FRAME_INTERVAL_NS = 95_000_000L;

    /** Back off the optional recorder, never the live preview, after repeated missed deadlines. */
    static final class PreviewPacing {
        private long lastRenderNs = -1;
        private long lastSlowNs = -1;
        private long reducedUntilNs = -1;

        long onRender(long now) {
            if (lastRenderNs >= 0 && now - lastRenderNs >= 70_000_000L) {
                if (now < reducedUntilNs || (lastSlowNs >= 0 && now - lastSlowNs <= 1_000_000_000L)) {
                    reducedUntilNs = now + 3_000_000_000L;
                }
                lastSlowNs = now;
            }
            lastRenderNs = now;
            return now < reducedUntilNs ? 2L * MIN_FRAME_INTERVAL_NS : MIN_FRAME_INTERVAL_NS;
        }
    }

    public static final int MIN_KEEP_FRAMES = 5;
    public static final long MIN_KEEP_BYTES = 16L * 1024L;
    public static final long MAX_DURATION_MS = 10L * 60L * 1000L;

    public static final int REC_STATE_IDLE = 0;
    public static final int REC_STATE_RECORDING = 1;
    public static final int REC_STATE_SAVING = 2;
    public static final int REC_STATE_SAVED = 3;
    public static final int REC_STATE_DISCARDED = 4;
    public static final int REC_STATE_FAILED = 5;
    public static final int REC_STATE_USB_SAVED = 6;

    public static final String USB_SYNC_DONE_FILE = ".usb_sync_done";
    public static final String USB_STATE_FILE = ".usb_state";

    private static final AtomicInteger CLIP_SEQ = new AtomicInteger(0);

    private RecordingPolicy() {
    }

    public static int macroblockCount(int width, int height) {
        if (width <= 0 || height <= 0) {
            return Integer.MAX_VALUE;
        }
        return ((width + 15) / 16) * ((height + 15) / 16);
    }

    public static boolean fitsSoftwareAvcLevel2(int width, int height) {
        return width > 0 && height > 0
                && (width % 16) == 0 && (height % 16) == 0
                && macroblockCount(width, height) <= SW_AVC_MAX_MACROBLOCKS;
    }

    public static int[][] encoderProfiles(boolean isSoftware) {
        if (isSoftware) {
            return new int[][] {
                    { SW_PRIMARY_WIDTH, SW_PRIMARY_HEIGHT, SW_PRIMARY_BITRATE },
                    { FALLBACK_WIDTH, FALLBACK_HEIGHT, FALLBACK_BITRATE },
                    { SW_SAFE_WIDTH, SW_SAFE_HEIGHT, SW_SAFE_BITRATE },
                    { SW_MIN_WIDTH, SW_MIN_HEIGHT, SW_MIN_BITRATE }
            };
        }
        return new int[][] {
                { DEFAULT_WIDTH, DEFAULT_HEIGHT, DEFAULT_BITRATE },
                { SW_PRIMARY_WIDTH, SW_PRIMARY_HEIGHT, SW_PRIMARY_BITRATE },
                { FALLBACK_WIDTH, FALLBACK_HEIGHT, FALLBACK_BITRATE }
        };
    }

    /**
     * Generates a unique base clip name `vav_YYYYMMDD_HHMMSS_SSS_NN` so rapid sessions never collide.
     */
    public static String nextClipBaseName(long epochMs) {
        int seq = CLIP_SEQ.incrementAndGet() % 100;
        if (seq < 0) seq = -seq;
        SimpleDateFormat fmt = new SimpleDateFormat("yyyyMMdd_HHmmss_SSS", Locale.US);
        return "vav_" + fmt.format(new Date(epochMs)) + String.format(Locale.US, "_%02d", seq);
    }

    /**
     * Clamps a nanosecond presentation timestamp to be strictly monotonic (>= +1 ms on stall/rewind).
     */
    public static long clampMonotonicNs(long candidateNs, long lastNs) {
        if (lastNs < 0L) {
            return Math.max(0L, candidateNs);
        }
        return (candidateNs > lastNs) ? candidateNs : (lastNs + 1_000_000L);
    }

    /**
     * Clamps a microsecond muxer timestamp to be strictly monotonic (>= +1 ms on stall/rewind).
     */
    public static long clampMonotonicUs(long candidateUs, long lastUs) {
        if (lastUs < 0L) {
            return Math.max(0L, candidateUs);
        }
        return (candidateUs > lastUs) ? candidateUs : (lastUs + 1_000L);
    }

    public static boolean shouldKeepClip(int framesWritten, long fileBytes) {
        return framesWritten >= MIN_KEEP_FRAMES && fileBytes >= MIN_KEEP_BYTES;
    }

    public static int computeScaledVavWidth(int outW, int outH) {
        if ((outW == 1780 || outW == 1920) && outH == 720) {
            return 640;
        }
        return Math.min(outW / 2, Math.max(120, Math.round(outH * (640.0f / 720.0f))));
    }

    public static float computeLiveCropSpan(int liveW, int outH) {
        return Math.min(1.0f, (liveW * (720.0f / Math.max(1, outH))) / (float) VavCalibration.IMG_W);
    }

    /**
     * Converts bottom-up GL_RGBA pixels (width*height*4) into top-down BT.601 YUV420
     * (I420 when semiPlanar=false, NV12 when semiPlanar=true) using zero heap allocations.
     */
    public static void rgbaBottomUpToYuv420(byte[] rgba, int width, int height,
                                            byte[] yuvOut, boolean semiPlanar) {
        int ySize = width * height;
        int uvPlaneSize = (width >> 1) * (height >> 1);
        int rowBytes = width * 4;
        for (int y = 0; y < height; y++) {
            int srcRow = (height - 1 - y) * rowBytes;
            int yRow = y * width;
            boolean evenRow = (y & 1) == 0;
            int uvRowBase = (y >> 1) * (width >> 1);
            for (int x = 0; x < width; x++) {
                int p = srcRow + (x << 2);
                int r = rgba[p] & 0xFF;
                int g = rgba[p + 1] & 0xFF;
                int b = rgba[p + 2] & 0xFF;

                int yv = ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16;
                if (yv < 16) yv = 16;
                else if (yv > 235) yv = 235;
                yuvOut[yRow + x] = (byte) yv;

                if (evenRow && (x & 1) == 0) {
                    int uv = ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128;
                    int vv = ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128;
                    if (uv < 16) uv = 16;
                    else if (uv > 240) uv = 240;
                    if (vv < 16) vv = 16;
                    else if (vv > 240) vv = 240;
                    int uvIdx = uvRowBase + (x >> 1);
                    if (semiPlanar) {
                        int off = ySize + (uvIdx << 1);
                        yuvOut[off] = (byte) uv;
                        yuvOut[off + 1] = (byte) vv;
                    } else {
                        yuvOut[ySize + uvIdx] = (byte) uv;
                        yuvOut[ySize + uvPlaneSize + uvIdx] = (byte) vv;
                    }
                }
            }
        }
    }

    /**
     * Removes stale .part files older than stalePartAgeMs and prunes oldest .mp4 files
     * until file count <= maxFiles and total bytes <= maxBytes.
     */
    public static void enforceLocalRetention(File dir, long maxBytes, int maxFiles,
                                             long stalePartAgeMs, long nowMs) {
        if (dir == null || !dir.isDirectory()) {
            return;
        }
        File[] children = dir.listFiles();
        if (children == null || children.length == 0) {
            return;
        }

        List<File> mp4s = new ArrayList<File>();
        long totalBytes = 0L;
        for (int i = 0; i < children.length; i++) {
            File f = children[i];
            if (!f.isFile()) continue;
            String name = f.getName();
            if (name.endsWith(".part")) {
                long age = nowMs - f.lastModified();
                if (age > stalePartAgeMs) {
                    f.delete();
                }
            } else if (name.endsWith(".mp4")) {
                mp4s.add(f);
                totalBytes += Math.max(0L, f.length());
            }
        }

        if (mp4s.size() <= maxFiles && totalBytes <= maxBytes) {
            return;
        }

        Collections.sort(mp4s, new Comparator<File>() {
            @Override
            public int compare(File a, File b) {
                long ta = a.lastModified();
                long tb = b.lastModified();
                if (ta < tb) return -1;
                if (ta > tb) return 1;
                return a.getName().compareTo(b.getName());
            }
        });

        int remaining = mp4s.size();
        for (int i = 0; i < mp4s.size() && (remaining > maxFiles || totalBytes > maxBytes); i++) {
            File old = mp4s.get(i);
            long len = Math.max(0L, old.length());
            if (old.delete()) {
                totalBytes -= len;
                remaining--;
            }
        }
    }

    public static String formatDurationMmSs(long elapsedMs) {
        long sec = Math.max(0L, elapsedMs / 1000L);
        long mm = sec / 60L;
        long ss = sec % 60L;
        return String.format(Locale.US, "%02d:%02d", mm, ss);
    }

    public static String formatSizeMb(long bytes) {
        if (bytes < 0L) bytes = 0L;
        if (bytes < 1024L * 1024L) {
            return (bytes / 1024L) + "KB";
        }
        return String.format(Locale.US, "%.1fMB", bytes / (1024.0 * 1024.0));
    }

    public static boolean isClipListedInSyncMarker(String markerText, String clipFileName) {
        if (markerText == null || markerText.length() == 0
                || clipFileName == null || clipFileName.length() == 0) {
            return false;
        }
        int len = markerText.length();
        int i = 0;
        while (i < len) {
            while (i < len && Character.isWhitespace(markerText.charAt(i))) {
                i++;
            }
            int start = i;
            while (i < len && !Character.isWhitespace(markerText.charAt(i))) {
                i++;
            }
            if (i > start && markerText.regionMatches(start, clipFileName, 0, clipFileName.length())
                    && (i - start) == clipFileName.length()) {
                return true;
            }
        }
        return false;
    }

    public static boolean isUsbMarkedAbsent(String usbStateText) {
        return usbStateText != null && "none".equals(usbStateText.trim());
    }

    private static String formatClipMeta(long bytes, long elapsedMs) {
        long sec = Math.max(0L, elapsedMs / 1000L);
        if (bytes > 0L && sec > 0L) {
            return " (" + formatSizeMb(bytes) + " · " + sec + "초)";
        } else if (bytes > 0L) {
            return " (" + formatSizeMb(bytes) + ")";
        }
        return "";
    }

    public static String formatBadgeText(int state, long elapsedMs) {
        switch (state) {
            case REC_STATE_RECORDING:
                return "녹화중 " + formatDurationMmSs(elapsedMs);
            case REC_STATE_SAVING:
                return "녹화 종료 · 저장중...";
            case REC_STATE_SAVED:
                return "내부 저장 · USB 복사중";
            case REC_STATE_USB_SAVED:
                return "USB 저장 완료";
            case REC_STATE_DISCARDED:
                return "녹화 종료 (미저장)";
            case REC_STATE_FAILED:
                return "녹화 저장 실패";
            default:
                return "";
        }
    }

    public static String formatBannerText(int state, long bytes, long elapsedMs, boolean partial) {
        switch (state) {
            case REC_STATE_RECORDING:
                return "녹화 시작";
            case REC_STATE_SAVING:
                return "녹화 종료 · 저장중...";
            case REC_STATE_SAVED: {
                String prefix = partial ? "내부 부분 저장" : "내부 저장 완료";
                return prefix + formatClipMeta(bytes, elapsedMs) + " · USB 복사중...";
            }
            case REC_STATE_USB_SAVED: {
                String prefix = partial ? "USB 부분 저장 완료 · 분리 가능" : "USB 저장 완료 · 분리 가능";
                return prefix + formatClipMeta(bytes, elapsedMs);
            }
            case REC_STATE_DISCARDED:
                return "녹화 종료 (짧은 구간 미저장)";
            case REC_STATE_FAILED:
                return "녹화 종료 · 저장 실패";
            default:
                return "";
        }
    }

    public static String formatInternalOnlyBannerText(long bytes, long elapsedMs, boolean partial) {
        String prefix = partial ? "내부 부분 저장" : "내부 저장 완료";
        return prefix + formatClipMeta(bytes, elapsedMs) + " · USB 미연결";
    }

    public static String formatUsbPendingTimeoutBannerText() {
        return "내부 저장 유지 · USB 연결 시 자동 복사";
    }
}
