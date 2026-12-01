package dev.hkgvav.probe;

/**
 * Calibrated Kia Niro EV (DE_PE) rear-camera Kannala-Brandt fisheye intrinsics, extrinsics,
 * and physical body dimensions for real-time BEV Virtual Around View.
 * Pure Java (host-testable without Android dependencies).
 */
public final class VavCalibration {
    // Verified intrinsics & extrinsics from real-car session-20261129-220322 calibration.json
    public static final float FX = 492.4268f;
    public static final float FY = 374.4510f;
    public static final float K1 = 0.0235f;
    public static final float K2 = 0.1552f;
    public static final float CX = 635.5000f;
    public static final float CY = 405.9306f;

    public static final float PITCH_DEG = 39.7956f;
    public static final float ROLL_DEG = -0.7787f;
    public static final float YAW_DEG = 1.8065f;
    public static final float CAM_Z = 0.8523f;
    public static final float CAM_X = -0.8662f;

    public static final float IMG_W = 1280.0f;
    public static final float IMG_H = 720.0f;

    // Kia Niro EV (DE_PE) dimensions in meters (origin = rear axle center on ground Z=0)
    public static final double WHEELBASE_M = 2.700;
    public static final double STEER_RATIO = 13.3;
    public static final double REAR_OVERHANG_M = 0.855;
    public static final double FRONT_OVERHANG_M = 0.820;
    public static final double LENGTH_M = 4.375;
    public static final double WIDTH_MIRRORS_M = 1.940;
    public static final double TRACK_M = 1.565;
    public static final double REAR_TRACK_M = 1.580;

    private VavCalibration() {
    }

    /**
     * Projects ground point (xVeh, yVeh, Z=0) in vehicle body frame to camera pixel coords (u, v).
     * Returns true if point lies in front of camera (zc > 0.05).
     */
    public static boolean projectGroundToImage(double xVeh, double yVeh, double[] outUv) {
        double dx = -(xVeh - CAM_X);
        double dy = -yVeh;
        double dz = CAM_Z;

        double yaw = Math.toRadians(YAW_DEG);
        double pitch = Math.toRadians(PITCH_DEG);
        double roll = Math.toRadians(ROLL_DEG);

        double cy = Math.cos(yaw);
        double sy = Math.sin(yaw);
        double cp = Math.cos(pitch);
        double sp = Math.sin(pitch);
        double cr = Math.cos(roll);
        double sr = Math.sin(roll);

        double pf = dx * cy + dy * sy;
        double pr = -dx * sy + dy * cy;
        double pd = dz;

        double zc = pf * cp + pd * sp;
        if (zc <= 0.05) {
            return false;
        }
        double yc = -pf * sp + pd * cp;
        double xc = pr;

        double xc2 = xc * cr - yc * sr;
        double yc2 = xc * sr + yc * cr;

        double invZ = 1.0 / zc;
        double xn = xc2 * invZ;
        double yn = yc2 * invZ;
        double r = Math.hypot(xn, yn);
        double th = Math.atan(r);
        double t2 = th * th;
        double thd = th * (1.0 + K1 * t2 + K2 * t2 * t2);
        double sc = r > 1e-8 ? (thd / r) : 1.0;

        outUv[0] = CX + FX * sc * xn;
        outUv[1] = CY + FY * sc * yn;
        return true;
    }
}
