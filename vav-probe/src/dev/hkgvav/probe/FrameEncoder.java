package dev.hkgvav.probe;

import android.graphics.Bitmap;
import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.graphics.YuvImage;
import java.io.OutputStream;
import java.nio.ByteBuffer;
import java.util.Locale;

/**
 * Helpers for preview buffer sizing, JPEG encoding (YUV & RGBA8888), and raw frame statistics.
 */
public final class FrameEncoder {
    public static final int FORMAT_RGBA8888 = -1;

    private FrameEncoder() {
    }

    public static int expectedSize(int w, int h, int format) {
        if (w <= 0 || h <= 0) {
            return 720 * 480 * 2;
        }
        if (format == FORMAT_RGBA8888) {
            return w * h * 4;
        }
        if (format == ImageFormat.NV21) {
            return (w * h * 3) / 2;
        }
        if (format == ImageFormat.YUY2) {
            return w * h * 2;
        }
        if (format == ImageFormat.YV12) {
            int yStride = (w + 15) & ~15;
            int cStride = ((yStride / 2) + 15) & ~15;
            return yStride * h + cStride * h;
        }
        return Math.max(w * h * 2, 720 * 480 * 2);
    }

    public static boolean encodeJpeg(byte[] raw, int len, int w, int h, int format, int quality, OutputStream out) {
        if (raw == null || out == null || w <= 0 || h <= 0) {
            return false;
        }
        if (format == FORMAT_RGBA8888) {
            return encodeRgbaJpeg(raw, len, w, h, quality, out);
        }
        if (format != ImageFormat.NV21 && format != ImageFormat.YUY2) {
            return false;
        }
        if (len < expectedSize(w, h, format)) {
            return false;
        }
        try {
            YuvImage yuv = new YuvImage(raw, format, w, h, null);
            return yuv.compressToJpeg(new Rect(0, 0, w, h), quality, out);
        } catch (Throwable ignored) {
            return false;
        }
    }

    public static boolean encodeRgbaJpeg(byte[] rgba, int len, int w, int h, int quality, OutputStream out) {
        if (rgba == null || out == null || w <= 0 || h <= 0) {
            return false;
        }
        int need = w * h * 4;
        if (len < need || rgba.length < need) {
            return false;
        }
        Bitmap bmp = null;
        try {
            bmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888);
            bmp.copyPixelsFromBuffer(ByteBuffer.wrap(rgba, 0, need));
            return bmp.compress(Bitmap.CompressFormat.JPEG, quality, out);
        } catch (Throwable ignored) {
            return false;
        } finally {
            if (bmp != null) {
                try {
                    bmp.recycle();
                } catch (Throwable ignored) {
                }
            }
        }
    }

    public static String summarizeBuffer(byte[] data, int len) {
        if (data == null || len <= 0) {
            return "empty";
        }
        int n = Math.min(len, data.length);
        int headLen = Math.min(16, n);
        String headHex = CanSignals.toHex(data, 0, headLen);
        int min = 255;
        int max = 0;
        long sum = 0;
        int nonZero = 0;
        int step = Math.max(1, n / 4096);
        int samples = 0;
        for (int i = 0; i < n; i += step) {
            int v = data[i] & 0xFF;
            if (v < min) min = v;
            if (v > max) max = v;
            if (v != 0) nonZero++;
            sum += v;
            samples++;
        }
        double mean = samples > 0 ? (sum / (double) samples) : 0.0;
        return String.format(Locale.US,
                "len=%d head=%s samples=%d nz=%d min=%d max=%d mean=%.1f",
                n, headHex, samples, nonZero, min, max, mean);
    }
}
