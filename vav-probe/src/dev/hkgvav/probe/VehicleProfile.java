package dev.hkgvav.probe;

import java.util.Locale;

/**
 * Vehicle-specific HSCAN mux mapping and physical Ackermann geometry profiles.
 * Pure Java (zero android.* dependencies) so HostTests verifies multi-car decoding and kinematics.
 */
public final class VehicleProfile {
    public static final int DEFAULT_GEAR_P = 0;
    public static final int DEFAULT_GEAR_R = 7;
    public static final int DEFAULT_GEAR_N = 6;
    public static final int DEFAULT_GEAR_D = 5;

    public static final VehicleProfile NIRO_EV = new VehicleProfile(
            "de22ev",
            "Kia Niro EV (DE22EV / tcc897x)",
            0x29,
            0x46,
            0x21,
            6,
            1,
            3,
            5,
            DEFAULT_GEAR_P,
            DEFAULT_GEAR_R,
            DEFAULT_GEAR_N,
            DEFAULT_GEAR_D,
            1,
            0x11,
            0x3E,
            0x3B,
            VavCalibration.WHEELBASE_M,
            VavCalibration.TRACK_M,
            VavCalibration.REAR_TRACK_M,
            VavCalibration.EFFECTIVE_REAR_TRACK_M,
            VavCalibration.REAR_OVERHANG_M,
            VavCalibration.FRONT_OVERHANG_M,
            VavCalibration.WIDTH_MIRRORS_M,
            VavCalibration.STEER_RATIO,
            VavCalibration.FX,
            VavCalibration.FY,
            VavCalibration.K1,
            VavCalibration.K2,
            VavCalibration.CX,
            VavCalibration.CY,
            VavCalibration.PITCH_DEG,
            VavCalibration.ROLL_DEG,
            VavCalibration.YAW_DEG,
            VavCalibration.CAM_Z,
            VavCalibration.CAM_X,
            285.0f,
            620.0f,
            22.0f,
            false,
            false
    );

    public static final VehicleProfile IKPE2 = new VehicleProfile(
            "ikpe2",
            "Genesis G70 (IKPE2 / tcc803x)",
            0x6E,
            0x53,
            0x5E,
            2,
            1,
            0,
            -1,
            DEFAULT_GEAR_P,
            DEFAULT_GEAR_R,
            DEFAULT_GEAR_N,
            DEFAULT_GEAR_D,
            1,
            -1,
            -1,
            -1,
            2.835,
            1.596,
            1.604,
            1.560,
            1.045,
            0.805,
            2.050,
            12.8,
            400.0f,
            285.0f,
            0.020f,
            0.120f,
            640.0f,
            380.0f,
            16.0f,
            0.0f,
            2.0f,
            0.680f,
            -1.055f,
            340.0f,
            620.0f,
            22.0f,
            false,
            false
    );

    // The 2020 CN7 shares IKPE2 CAN IDs. Select by product only, never by bus traffic alone.
    // Wheelbase and 16-inch tracks from the CN7 manual. Optical values remain a starting point.
    public static final VehicleProfile CN7 = new VehicleProfile(
            "cn7", "Hyundai Avante CN7 (2020 / tcc897x)",
            0x6E, 0x53, 0x5E, 2, 1, 0, -1,
            DEFAULT_GEAR_P, DEFAULT_GEAR_R, DEFAULT_GEAR_N, DEFAULT_GEAR_D, 1,
            -1, -1, -1,
            2.720, 1.585, 1.596, IKPE2.effectiveRearTrackM,
            IKPE2.rearOverhangM, IKPE2.frontOverhangM, IKPE2.widthMirrorsM, IKPE2.defaultSteerRatio,
            IKPE2.fx, IKPE2.fy, IKPE2.k1, IKPE2.k2, IKPE2.cx, IKPE2.cy,
            IKPE2.pitchDeg, IKPE2.rollDeg, IKPE2.yawDeg, IKPE2.camZ, IKPE2.camX,
            IKPE2.minVPx, IKPE2.bumperVEdge, IKPE2.bumperVArch, false, false);

    public static final VehicleProfile[] ALL_PROFILES = new VehicleProfile[] {
            NIRO_EV,
            IKPE2
    };

    public final String id;
    public final String displayName;
    public final int fnWhlSpd11;
    public final int fnSas11;
    public final int fnGear;
    public final int gearMinLen;
    public final int gearByteIndex;
    public final int gearBitShift;
    public final int readyByteIndex;
    public final int gearValP;
    public final int gearValR;
    public final int gearValN;
    public final int gearValD;
    public final int sasSign;
    public final int fnSpeed;
    public final int fnEsp12;
    public final int fnPas11;
    public final double wheelbaseM;
    public final double trackM;
    public final double rearTrackM;
    public final double effectiveRearTrackM;
    public final double rearOverhangM;
    public final double frontOverhangM;
    public final double widthMirrorsM;
    public final double defaultSteerRatio;
    public final float fx;
    public final float fy;
    public final float k1;
    public final float k2;
    public final float cx;
    public final float cy;
    public final float pitchDeg;
    public final float rollDeg;
    public final float yawDeg;
    public final float camZ;
    public final float camX;
    public final float minVPx;
    public final float bumperVEdge;
    public final float bumperVArch;
    public final boolean isOverride;
    public final boolean isLearned;

    private VehicleProfile(
            String id,
            String displayName,
            int fnWhlSpd11,
            int fnSas11,
            int fnGear,
            int gearMinLen,
            int gearByteIndex,
            int gearBitShift,
            int readyByteIndex,
            int gearValP,
            int gearValR,
            int gearValN,
            int gearValD,
            int sasSign,
            int fnSpeed,
            int fnEsp12,
            int fnPas11,
            double wheelbaseM,
            double trackM,
            double rearTrackM,
            double effectiveRearTrackM,
            double rearOverhangM,
            double frontOverhangM,
            double widthMirrorsM,
            double defaultSteerRatio,
            float fx,
            float fy,
            float k1,
            float k2,
            float cx,
            float cy,
            float pitchDeg,
            float rollDeg,
            float yawDeg,
            float camZ,
            float camX,
            float minVPx,
            float bumperVEdge,
            float bumperVArch,
            boolean isOverride,
            boolean isLearned) {
        this.id = id;
        this.displayName = displayName;
        this.fnWhlSpd11 = fnWhlSpd11;
        this.fnSas11 = fnSas11;
        this.fnGear = fnGear;
        this.gearMinLen = gearMinLen;
        this.gearByteIndex = gearByteIndex;
        this.gearBitShift = gearBitShift;
        this.readyByteIndex = readyByteIndex;
        this.gearValP = gearValP;
        this.gearValR = gearValR;
        this.gearValN = gearValN;
        this.gearValD = gearValD;
        this.sasSign = (sasSign < 0) ? -1 : 1;
        this.fnSpeed = fnSpeed;
        this.fnEsp12 = fnEsp12;
        this.fnPas11 = fnPas11;
        this.wheelbaseM = wheelbaseM;
        this.trackM = trackM;
        this.rearTrackM = rearTrackM;
        this.effectiveRearTrackM = effectiveRearTrackM;
        this.rearOverhangM = rearOverhangM;
        this.frontOverhangM = frontOverhangM;
        this.widthMirrorsM = widthMirrorsM;
        this.defaultSteerRatio = defaultSteerRatio;
        this.fx = fx;
        this.fy = fy;
        this.k1 = k1;
        this.k2 = k2;
        this.cx = cx;
        this.cy = cy;
        this.pitchDeg = pitchDeg;
        this.rollDeg = rollDeg;
        this.yawDeg = yawDeg;
        this.camZ = camZ;
        this.camX = camX;
        this.minVPx = minVPx;
        this.bumperVEdge = bumperVEdge;
        this.bumperVArch = bumperVArch;
        this.isOverride = isOverride;
        this.isLearned = isLearned;
    }

    /** Returns a copy with overridden optical/bumper/body parameters while preserving HSCAN mux mapping. */
    public VehicleProfile withCalibration(
            float fx, float fy, float k1, float k2, float cx, float cy,
            float pitchDeg, float rollDeg, float yawDeg, float camZ, float camX,
            float minVPx, float bumperVEdge, float bumperVArch,
            double wheelbaseM, double trackM, double rearTrackM, double effectiveRearTrackM,
            double rearOverhangM, double frontOverhangM, double widthMirrorsM, double defaultSteerRatio) {
        return new VehicleProfile(
                this.id, this.displayName,
                this.fnWhlSpd11, this.fnSas11, this.fnGear, this.gearMinLen,
                this.gearByteIndex, this.gearBitShift, this.readyByteIndex,
                this.gearValP, this.gearValR, this.gearValN, this.gearValD, this.sasSign,
                this.fnSpeed, this.fnEsp12, this.fnPas11,
                wheelbaseM, trackM, rearTrackM, effectiveRearTrackM,
                rearOverhangM, frontOverhangM, widthMirrorsM, defaultSteerRatio,
                fx, fy, k1, k2, cx, cy,
                pitchDeg, rollDeg, yawDeg, camZ, camX, minVPx, bumperVEdge, bumperVArch,
                true, this.isLearned);
    }

    /** Returns a copy with a learned/custom HSCAN mux mapping while preserving optical/body geometry. */
    public VehicleProfile withCanMap(
            String id,
            String displayName,
            int fnWhlSpd11,
            int fnSas11,
            int fnGear,
            int gearMinLen,
            int gearByteIndex,
            int gearBitShift,
            int gearValP,
            int gearValR,
            int gearValN,
            int gearValD,
            int sasSign,
            boolean isLearned) {
        return new VehicleProfile(
                id, displayName,
                fnWhlSpd11 & 0xFF, fnSas11 & 0xFF, fnGear & 0xFF,
                Math.max(1, gearMinLen), Math.max(0, gearByteIndex), Math.max(0, Math.min(4, gearBitShift)),
                -1,
                gearValP & 0x0F, gearValR & 0x0F, gearValN & 0x0F, gearValD & 0x0F,
                (sasSign < 0) ? -1 : 1,
                -1, -1, -1,
                this.wheelbaseM, this.trackM, this.rearTrackM, this.effectiveRearTrackM,
                this.rearOverhangM, this.frontOverhangM, this.widthMirrorsM, this.defaultSteerRatio,
                this.fx, this.fy, this.k1, this.k2, this.cx, this.cy,
                this.pitchDeg, this.rollDeg, this.yawDeg, this.camZ, this.camX,
                this.minVPx, this.bumperVEdge, this.bumperVArch,
                this.isOverride, isLearned);
    }

    public static VehicleProfile findById(String id) {
        if (id == null) {
            return null;
        }
        String needle = id.trim().toLowerCase(Locale.US);
        if ("cn7".equals(needle)) return CN7;
        for (int i = 0; i < ALL_PROFILES.length; i++) {
            if (ALL_PROFILES[i].id.equals(needle)) {
                return ALL_PROFILES[i];
            }
        }
        return null;
    }

    /** True if this profile has identical optical, bumper, and body dimensions to {@code o}. */
    public boolean sameGeometryAs(VehicleProfile o) {
        if (this == o) return true;
        if (o == null || !this.id.equals(o.id)) return false;
        return Float.compare(fx, o.fx) == 0
                && Float.compare(fy, o.fy) == 0
                && Float.compare(k1, o.k1) == 0
                && Float.compare(k2, o.k2) == 0
                && Float.compare(cx, o.cx) == 0
                && Float.compare(cy, o.cy) == 0
                && Float.compare(pitchDeg, o.pitchDeg) == 0
                && Float.compare(rollDeg, o.rollDeg) == 0
                && Float.compare(yawDeg, o.yawDeg) == 0
                && Float.compare(camZ, o.camZ) == 0
                && Float.compare(camX, o.camX) == 0
                && Float.compare(minVPx, o.minVPx) == 0
                && Float.compare(bumperVEdge, o.bumperVEdge) == 0
                && Float.compare(bumperVArch, o.bumperVArch) == 0
                && Double.compare(wheelbaseM, o.wheelbaseM) == 0
                && Double.compare(trackM, o.trackM) == 0
                && Double.compare(rearTrackM, o.rearTrackM) == 0
                && Double.compare(effectiveRearTrackM, o.effectiveRearTrackM) == 0
                && Double.compare(rearOverhangM, o.rearOverhangM) == 0
                && Double.compare(frontOverhangM, o.frontOverhangM) == 0
                && Double.compare(widthMirrorsM, o.widthMirrorsM) == 0
                && Double.compare(defaultSteerRatio, o.defaultSteerRatio) == 0;
    }

    public static VehicleProfile forDevice(String buildProduct, String boardPlatform) {
        String prod = (buildProduct == null) ? "" : buildProduct.trim().toLowerCase(Locale.US);
        String plat = (boardPlatform == null) ? "" : boardPlatform.trim().toLowerCase(Locale.US);
        if ("cn7".equals(prod) || prod.startsWith("cn7.")) return CN7;
        if (prod.startsWith("ikpe") || prod.contains("ikpe2") || plat.contains("tcc803")) {
            return IKPE2;
        }
        return NIRO_EV;
    }

    public boolean matchesCanMap(VehicleProfile other) {
        return other != null && fnWhlSpd11 == other.fnWhlSpd11 && fnSas11 == other.fnSas11
                && sasSign == other.sasSign && fnGear == other.fnGear
                && gearMinLen == other.gearMinLen && gearByteIndex == other.gearByteIndex && gearBitShift == other.gearBitShift
                && gearValP == other.gearValP && gearValR == other.gearValR
                && gearValN == other.gearValN && gearValD == other.gearValD;
    }

    public int decodeGear(int fn, byte[] buf, int off, int len) {
        if ((fn & 0xFF) != fnGear || buf == null || off < 0 || len < gearMinLen) {
            return -1;
        }
        int idx = off + gearByteIndex;
        if (gearByteIndex >= len || idx < off || idx >= buf.length) {
            return -1;
        }
        int raw = (buf[idx] >> gearBitShift) & 0x0F;
        if (!isLearned) {
            return raw;
        }
        if (raw == gearValP) return DEFAULT_GEAR_P;
        if (raw == gearValR) return DEFAULT_GEAR_R;
        if (raw == gearValN) return DEFAULT_GEAR_N;
        if (raw == gearValD) return DEFAULT_GEAR_D;
        return 0x0E;
    }

    public int decodeReady(int fn, byte[] buf, int off, int len) {
        if (readyByteIndex < 0 || (fn & 0xFF) != fnGear || buf == null || off < 0 || len <= readyByteIndex) {
            return -1;
        }
        int idx = off + readyByteIndex;
        if (idx >= buf.length) {
            return -1;
        }
        return (buf[idx] >> 5) & 1;
    }
}
