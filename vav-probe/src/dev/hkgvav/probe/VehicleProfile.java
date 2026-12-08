package dev.hkgvav.probe;

import java.util.Locale;

/**
 * Vehicle-specific HSCAN mux mapping and physical Ackermann geometry profiles.
 * Pure Java (zero android.* dependencies) so HostTests verifies multi-car decoding and kinematics.
 */
public final class VehicleProfile {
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
            VavCalibration.STEER_RATIO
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
            12.8
    );

    public final String id;
    public final String displayName;
    public final int fnWhlSpd11;
    public final int fnSas11;
    public final int fnGear;
    public final int gearMinLen;
    public final int gearByteIndex;
    public final int gearBitShift;
    public final int readyByteIndex;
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
            double defaultSteerRatio) {
        this.id = id;
        this.displayName = displayName;
        this.fnWhlSpd11 = fnWhlSpd11;
        this.fnSas11 = fnSas11;
        this.fnGear = fnGear;
        this.gearMinLen = gearMinLen;
        this.gearByteIndex = gearByteIndex;
        this.gearBitShift = gearBitShift;
        this.readyByteIndex = readyByteIndex;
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
    }

    public static VehicleProfile forDevice(String buildProduct, String boardPlatform) {
        String prod = (buildProduct == null) ? "" : buildProduct.trim().toLowerCase(Locale.US);
        String plat = (boardPlatform == null) ? "" : boardPlatform.trim().toLowerCase(Locale.US);
        if (prod.startsWith("ikpe") || prod.contains("ikpe2") || plat.contains("tcc803")) {
            return IKPE2;
        }
        return NIRO_EV;
    }

    public int decodeGear(int fn, byte[] buf, int off, int len) {
        if ((fn & 0xFF) != fnGear || buf == null || off < 0 || len < gearMinLen) {
            return -1;
        }
        int idx = off + gearByteIndex;
        if (idx >= buf.length) {
            return -1;
        }
        return (buf[idx] >> gearBitShift) & 0x0F;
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
