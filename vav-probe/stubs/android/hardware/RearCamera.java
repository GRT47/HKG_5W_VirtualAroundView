package android.hardware;

import android.graphics.SurfaceTexture;
import android.view.SurfaceHolder;
import java.io.IOException;
import java.util.List;

/**
 * Compile-only stub for HKMC Gen5W framework android.hardware.RearCamera.
 * Never dexed or packaged into hooks.jar.
 */
public class RearCamera {
    public static RearCamera open() {
        throw new RuntimeException("stub");
    }

    public static RearCamera open(int cameraId) {
        throw new RuntimeException("stub");
    }

    public static int getNumberOfCameras() {
        throw new RuntimeException("stub");
    }

    public static int getGearStatus() {
        throw new RuntimeException("stub");
    }

    public static int getCameraType() {
        throw new RuntimeException("stub");
    }

    public final void setPreviewDisplay(SurfaceHolder holder) throws IOException {
        throw new RuntimeException("stub");
    }

    public final native void setPreviewTexture(SurfaceTexture surfaceTexture) throws IOException;

    public final void setPreviewCallback(PreviewCallback cb) {
        throw new RuntimeException("stub");
    }

    public final void setPreviewCallbackWithBuffer(PreviewCallback cb) {
        throw new RuntimeException("stub");
    }

    public final void addCallbackBuffer(byte[] callbackBuffer) {
        throw new RuntimeException("stub");
    }

    public final native void startPreview();

    public final void stopPreview() {
        throw new RuntimeException("stub");
    }

    public final void release() {
        throw new RuntimeException("stub");
    }

    public int checkVideoSignal() {
        throw new RuntimeException("stub");
    }

    public final native boolean previewEnabled();

    public Parameters getParameters() {
        throw new RuntimeException("stub");
    }

    public void setParameters(Parameters params) {
        throw new RuntimeException("stub");
    }

    public interface PreviewCallback {
        void onPreviewFrame(byte[] data, RearCamera camera);
    }

    public class Size {
        public int width;
        public int height;

        public Size(int w, int h) {
            width = w;
            height = h;
        }
    }

    public class Parameters {
        public String flatten() {
            throw new RuntimeException("stub");
        }

        public String get(String key) {
            throw new RuntimeException("stub");
        }

        public int getInt(String key) {
            throw new RuntimeException("stub");
        }

        public Size getPreviewSize() {
            throw new RuntimeException("stub");
        }

        public int getPreviewFormat() {
            throw new RuntimeException("stub");
        }

        public int getPreviewFrameRate() {
            throw new RuntimeException("stub");
        }

        public void getPreviewFpsRange(int[] range) {
            throw new RuntimeException("stub");
        }

        public void setPreviewSize(int width, int height) {
            throw new RuntimeException("stub");
        }

        public void setPreviewOverlay(int width, int height) {
            throw new RuntimeException("stub");
        }

        public Size getPreviewOverlay() {
            throw new RuntimeException("stub");
        }

        public float getHorizontalViewAngle() {
            throw new RuntimeException("stub");
        }

        public float getVerticalViewAngle() {
            throw new RuntimeException("stub");
        }

        public float getFocalLength() {
            throw new RuntimeException("stub");
        }

        public List<Integer> getSupportedPreviewFormats() {
            throw new RuntimeException("stub");
        }

        public List<Size> getSupportedPreviewSizes() {
            throw new RuntimeException("stub");
        }
    }
}
