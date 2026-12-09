package dev.hkgvav.probe;

import java.util.Locale;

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
    public static final double EFFECTIVE_REAR_TRACK_M = 1.515;
    public static final double DEFAULT_PITCH_OFFSET_DEG = 2.0;
    public static final double DEFAULT_YAW_OFFSET_DEG = -2.0;

    private VavCalibration() {
    }

    /**
     * Computes exact 4-wheel Ackermann inner steer angle (deg) from rear vs front average wheel speeds.
     * Solves 0.5*(hypot(R - TRACK_M/2, WHEELBASE_M) + hypot(R + TRACK_M/2, WHEELBASE_M)) / R = vFront / vRear.
     */
    public static double solveAckermannSteerDeg(double vRear, double vFront) {
        return solveAckermannSteerDeg(vRear, vFront, WHEELBASE_M, TRACK_M);
    }

    /**
     * Computes exact 4-wheel Ackermann inner steer angle (deg) from rear vs front average wheel speeds
     * for arbitrary vehicle wheelbase & track dimensions.
     */
    public static double solveAckermannSteerDeg(double vRear, double vFront, double wheelbaseM, double trackM) {
        if (Double.isNaN(vRear) || Double.isNaN(vFront) || vRear <= 0.1 || vFront <= vRear * 1.002) {
            return 0.0;
        }
        double target = vFront / vRear;
        double halfTrack = 0.5 * trackM;
        double lo = halfTrack + 0.20;
        double hi = 200.0;
        for (int i = 0; i < 28; i++) {
            double mid = 0.5 * (lo + hi);
            double rIn = Math.hypot(mid - halfTrack, wheelbaseM);
            double rOut = Math.hypot(mid + halfTrack, wheelbaseM);
            double ratio = (0.5 * (rIn + rOut)) / mid;
            if (ratio > target) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        double rCenter = 0.5 * (lo + hi);
        return Math.toDegrees(Math.atan(wheelbaseM / rCenter));
    }

    /**
     * Projects ground point (xVeh, yVeh, Z=0) in vehicle body frame to camera pixel coords (u, v).
     * Returns true if point lies in front of camera (zc > 0.05).
     */
    public static boolean projectGroundToImage(double xVeh, double yVeh, double[] outUv) {
        return projectGroundToImage(xVeh, yVeh, 0.0, outUv);
    }

    /**
     * Projects ground point (xVeh, yVeh, Z=0) with an interactive pitch trim offset in degrees.
     */
    public static boolean projectGroundToImage(double xVeh, double yVeh, double pitchOffsetDeg, double[] outUv) {
        return projectGroundToImage(VehicleProfile.NIRO_EV, xVeh, yVeh, pitchOffsetDeg, outUv);
    }

    /**
     * Projects ground point (xVeh, yVeh, Z=0) for a specific vehicle optical profile and pitch trim.
     */
    public static boolean projectGroundToImage(VehicleProfile vp, double xVeh, double yVeh, double pitchOffsetDeg, double[] outUv) {
        VehicleProfile p = (vp != null) ? vp : VehicleProfile.NIRO_EV;
        double dx = -(xVeh - p.camX);
        double dy = -yVeh;
        double dz = p.camZ;

        double yaw = Math.toRadians(p.yawDeg);
        double pitch = Math.toRadians(p.pitchDeg + pitchOffsetDeg);
        double roll = Math.toRadians(p.rollDeg);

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
        double thd = th * (1.0 + p.k1 * t2 + p.k2 * t2 * t2);
        double sc = r > 1e-8 ? (thd / r) : 1.0;

        outUv[0] = p.cx + p.fx * sc * xn;
        outUv[1] = p.cy + p.fy * sc * yn;
        return true;
    }

    /**
     * Resolves configured preview_size against head-unit platform.
     * On tcc897x (Niro EV), "default" maps to native analog NTSC 720x480 because Camera(0) HAL
     * defaults to 1280x720; on tcc803x (Genesis G70 etc.), "default" explicitly resolves to 1280x720
     * because the tcc803x HAL default 720x480 outputs stride-corrupted YUV422 stripes; on unknown
     * platforms, "default" returns null so the camera keeps its own HAL native default resolution.
     */
    public static int[] resolvePreviewSize(String prefSize, String boardPlatform) {
        String s = (prefSize == null) ? "" : prefSize.trim().toLowerCase(Locale.US);
        if ("1280x720".equals(s)) {
            return new int[] { 1280, 720 };
        }
        if ("800x480".equals(s)) {
            return new int[] { 800, 480 };
        }
        if ("640x480".equals(s)) {
            return new int[] { 640, 480 };
        }
        if ("720x480".equals(s)) {
            return new int[] { 720, 480 };
        }
        String plat = (boardPlatform == null) ? "" : boardPlatform.toLowerCase(Locale.US);
        if (plat.contains("tcc897")) {
            return new int[] { 720, 480 };
        }
        if (plat.contains("tcc803")) {
            return new int[] { 1280, 720 };
        }
        return null;
    }
}
