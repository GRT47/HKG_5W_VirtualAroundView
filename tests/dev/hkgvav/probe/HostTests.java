package dev.hkgvav.probe;

import java.io.ByteArrayOutputStream;
import java.io.DataInputStream;
import java.io.EOFException;
import java.io.File;
import java.io.FileInputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import dev.hkgvav.dashboard.DashboardModel;

/**
 * Host unit tests for HscanFramer and CanSignals, plus live Niro EV .hscan replay.
 */
public final class HostTests {
    private static int passed = 0;

    private static void check(boolean cond, String msg) {
        if (!cond) {
            throw new AssertionError("FAILED: " + msg);
        }
        passed++;
    }

    private static void checkClose(double actual, double expected, double tol, String msg) {
        if (Double.isNaN(actual) || Math.abs(actual - expected) > tol) {
            throw new AssertionError("FAILED: " + msg + " expected=" + expected + " actual=" + actual);
        }
        passed++;
    }

    private static byte[] buildPacket(int[] fns, byte[][] payloads) {
        byte[] p = new byte[HscanFramer.PACKET];
        p[0] = (byte) 0xFF;
        p[1] = 0x0B;
        p[2] = (byte) 0x8E;
        p[3] = 0x01;
        p[4] = (byte) 0x8B;
        p[5] = (byte) 0xC7;
        p[6] = 0x01;
        p[7] = 0x00;
        p[8] = (byte) 0xC7;
        int cnt = fns.length;
        p[9] = (byte) (cnt & 0xFF);
        p[10] = (byte) ((cnt >>> 8) & 0xFF);
        int pos = 11;
        for (int i = 0; i < cnt; i++) {
            p[pos++] = (byte) (fns[i] & 0xFF);
            p[pos++] = (byte) payloads[i].length;
            System.arraycopy(payloads[i], 0, p, pos, payloads[i].length);
            pos += payloads[i].length;
        }
        int x = 0;
        for (int i = 0; i < 263; i++) {
            x ^= (p[i] & 0xFF);
        }
        p[263] = (byte) x;
        return p;
    }

    private static void testFramerAndSignals() {
        CanSignals sig = new CanSignals();
        HscanFramer framer = new HscanFramer(sig);

        // WHL_SPD11: FL=10.0 kph (raw=320=0x0140), FR=10.5 (336=0x0150), RL=9.5 (304=0x0130), RR=10.0 (320)
        byte[] whl = new byte[] {
            0x40, 0x01, 0x50, 0x01, 0x30, 0x01, 0x40, 0x01
        };
        // SAS11: -12.3 deg -> raw = -123 = 0xFF85, spd = 20 deg/s (raw=5)
        byte[] sas = new byte[] {
            (byte) 0x85, (byte) 0xFF, 0x05, 0x07, 0x00
        };
        // VCU1: gear=7 (R) -> (7<<3)=0x38 at data[1], ready=1 -> bit5=0x20 at data[5]
        byte[] vcu = new byte[] { 0x00, 0x38, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00 };
        // EV_CP2: 20.5 kph -> raw = 41 = 0x0029
        byte[] evcp2 = new byte[] { 0x29, 0x00, 0x00 };
        // ESP12: brake = 12.3 bar -> raw = 123 = (1<<6) | 59 -> b[4]=1, b[3]=59<<2=236
        byte[] esp12 = new byte[] { 0x00, 0x00, 0x00, (byte) (59 << 2), 0x01, 0x00, 0x00, 0x00 };
        // PAS11
        byte[] pas11 = new byte[] { 0x11, 0x22, 0x33, 0x44 };

        byte[] good = buildPacket(
                new int[] { CanSignals.FN_WHL_SPD11, CanSignals.FN_SAS11, CanSignals.FN_VCU1, CanSignals.FN_EV_CP2, CanSignals.FN_ESP12, CanSignals.FN_PAS11 },
                new byte[][] { whl, sas, vcu, evcp2, esp12, pas11 });

        // Prepend garbage bytes + split feed
        byte[] stream = new byte[7 + good.length];
        Arrays.fill(stream, 0, 7, (byte) 0x55);
        System.arraycopy(good, 0, stream, 7, good.length);
        framer.feed(stream, 0, 50, 100L);
        framer.feed(stream, 50, stream.length - 50, 110L);

        check(framer.packets() == 1, "resynced good packet count");
        check(framer.badPackets() == 0, "no bad packets");
        check(framer.resyncs() == 1, "one resync from leading garbage");
        check(framer.records() == 6, "6 records parsed");

        CanSignals.Snapshot s = sig.snapshot();
        checkClose(s.whlFl, 10.0, 1e-4, "WHL FL");
        checkClose(s.whlFr, 10.5, 1e-4, "WHL FR");
        checkClose(s.whlRl, 9.5, 1e-4, "WHL RL");
        checkClose(s.whlRr, 10.0, 1e-4, "WHL RR");
        checkClose(s.sasDeg, -12.3, 1e-4, "SAS11 negative angle");
        check(s.sasSpd == 20, "SAS11 speed");
        check(s.gear == 7, "VCU1 gear R=7");
        check(s.ready == 1, "VCU1 ready=1");
        checkClose(s.evSpeedKph, 20.5, 1e-4, "EV_CP2 speed");
        checkClose(s.brakeBar, 12.3, 1e-4, "ESP12 brakeBar");
        check("11223344".equals(s.pas11Hex), "PAS11 hex");

        // Positive SAS11
        byte[] sasPos = new byte[] { 0x64, 0x00, 0x02, 0x07, 0x00 }; // +10.0 deg
        byte[] pkt2 = buildPacket(new int[] { CanSignals.FN_SAS11 }, new byte[][] { sasPos });
        framer.feed(pkt2, 0, pkt2.length, 120L);
        checkClose(sig.snapshot().sasDeg, 10.0, 1e-4, "SAS11 positive angle");

        // Corrupt XOR
        byte[] badXor = pkt2.clone();
        badXor[263] ^= 0x01;
        framer.feed(badXor, 0, badXor.length, 130L);
        check(framer.badPackets() == 1, "corrupt XOR rejected");

        // Bad record count
        byte[] badCnt = pkt2.clone();
        badCnt[9] = 99;
        int x = 0;
        for (int i = 0; i < 263; i++) x ^= (badCnt[i] & 0xFF);
        badCnt[263] = (byte) x;
        framer.feed(badCnt, 0, badCnt.length, 140L);
        check(framer.badPackets() == 2, "bad count rejected");
    }

    private static void testLiveCaptureReplay() throws Exception {
        File hscan = new File("G:\\github\\HKG_headunit_vess\\log\\HKG_VESS\\rec-20261109-082413.hscan");
        if (!hscan.isFile()) {
            System.out.println("HostTests: live .hscan not found, skipping replay check");
            return;
        }
        CanSignals sig = new CanSignals();
        HscanFramer framer = new HscanFramer(sig);
        DataInputStream dis = new DataInputStream(new FileInputStream(hscan));
        byte[] hdr = new byte[12];
        byte[] chunk = new byte[4096];
        try {
            while (true) {
                try {
                    dis.readFully(hdr);
                } catch (EOFException eof) {
                    break;
                }
                long dt = 0;
                for (int i = 0; i < 8; i++) dt |= (hdr[i] & 0xFFL) << (8 * i);
                int len = (hdr[8] & 0xFF)
                        | ((hdr[9] & 0xFF) << 8)
                        | ((hdr[10] & 0xFF) << 16)
                        | ((hdr[11] & 0xFF) << 24);
                if (len <= 0 || len > 1048576) {
                    throw new AssertionError("Invalid chunk len in live hscan: " + len);
                }
                if (chunk.length < len) {
                    chunk = new byte[len];
                }
                dis.readFully(chunk, 0, len);
                framer.feed(chunk, 0, len, dt);
            }
        } finally {
            dis.close();
        }
        check(framer.packets() == 3736, "live hscan packets == 3736, got " + framer.packets());
        check(framer.badPackets() == 0, "live hscan badPackets == 0, got " + framer.badPackets());
        check(sig.fnCount(CanSignals.FN_WHL_SPD11) == 934, "live WHL_SPD11 == 934, got " + sig.fnCount(CanSignals.FN_WHL_SPD11));
        check(sig.fnCount(CanSignals.FN_SAS11) == 934, "live SAS11 == 934, got " + sig.fnCount(CanSignals.FN_SAS11));
        check(sig.whlMinKph() > 40.0 && sig.whlMaxKph() < 95.0,
                "live WHL range plausible: " + sig.whlMinKph() + ".." + sig.whlMaxKph());
        check(sig.sasMinDeg() < -50.0 && sig.sasMaxDeg() > 5.0,
                "live SAS range plausible: " + sig.sasMinDeg() + ".." + sig.sasMaxDeg());
        System.out.println("HostTests: live .hscan replay OK (packets=" + framer.packets()
                + ", WHL=" + sig.fnCount(CanSignals.FN_WHL_SPD11)
                + ", SAS=" + sig.fnCount(CanSignals.FN_SAS11) + ")");
    }

    public static void main(String[] args) throws Exception {
        testFramerAndSignals();
        testLiveCaptureReplay();
        testSummaryFormatting();
        testVavCalibrationProjection();
        testVavMeshAndToroidalGeometry();
        testOdometrySyntheticAndTroughReversal();
        testOdometryHighTroughAndPlateauReversal();
        testOdometryStandstillDeadzone();
        testOdometryAbsTailCut();
        testSteerRatioAndWheelDiffFusion();
        testOnlineSteerCalibratorAndTuning();
        testRun3HscanOdometryReplay();
        testBootLoggerAndSessionIds();
        testPerfMetricsInstrumentation();
        testFramePacerAndCanZeroAlloc();
        testPerfMetricsEarlyOpenAndPacerReuse();
        testRecordingPolicyAndRetention();
        testCanIncompatibilityGuard();
        testPreviewSizePlatformPolicy();
        testVehicleProfileAndIkpe2CanDecoding();
        testCalibrationOverride();
        testDashboardModelParity();
        testMultiProfileAutoDetectAndCanLearner();
        testV0522Regressions();
        testCn7Compatibility();
        testGlslShaderSanity();
        System.out.println("HostTests: ALL PASSED (" + passed + " checks)");
    }

    private static void testVavMeshAndToroidalGeometry() {
        VavMesh mesh = VavMesh.get();
        VavMesh.FuseMesh fuse = mesh.fuse;
        VavMesh.WedgeMesh wedge = mesh.wedge;

        check(fuse.vertexCount == (VavMesh.FUSE_NX + 1) * (VavMesh.FUSE_NY + 1), "fuse vertex count");
        check(fuse.indexCount > 100 && (fuse.indexCount % 3) == 0, "fuse non-empty triangles: " + fuse.indexCount);
        check(wedge.vertexCount == (VavMesh.WEDGE_NX + 1) * (VavMesh.WEDGE_NY + 1), "wedge vertex count");
        check(wedge.indexCount > 50 && (wedge.indexCount % 3) == 0, "wedge non-empty triangles: " + wedge.indexCount);
        check(mesh.gridVertexCount == 32, "grid 16 lines = 32 verts");

        float maxFuseAlpha = 0.0f;
        for (int i = 0; i < fuse.vertexCount; i++) {
            int b = i * VavMesh.FUSE_FLOATS_PER_VERT;
            float uN = fuse.vertices[b + 2];
            float vN = fuse.vertices[b + 3];
            float alpha = fuse.vertices[b + 4];
            float qDepth = fuse.vertices[b + 6];
            if (alpha > maxFuseAlpha) maxFuseAlpha = alpha;
            check(uN >= 0.0f && uN <= 1.0f, "fuse uN in [0,1]");
            check(vN >= 0.0f && vN <= 1.0f, "fuse vN in [0,1]");
            check(alpha >= 0.0f && alpha <= VavMesh.FUSE_MAX_ALPHA + 0.001f, "fuse alpha in [0,0.74]: " + alpha);
            check(qDepth >= 0.049f && qDepth <= 0.991f, "fuse qDepth in [0.05,0.99]");
        }
        check(maxFuseAlpha > 0.70f, "fuse peak alpha > 0.70 for crisp overwrite: " + maxFuseAlpha);
        // Verify qDepth sweet spot near (-0.76 - 0.58, 0) beats far edge & bumper edge
        int cols = VavMesh.FUSE_NY + 1;
        float sweetDepth = 1.0f;
        float farDepth = 0.0f;
        float nearDepth = 0.0f;
        for (int i = 0; i <= VavMesh.FUSE_NX; i++) {
            int jMid = VavMesh.FUSE_NY / 2;
            int b = (i * cols + jMid) * VavMesh.FUSE_FLOATS_PER_VERT;
            double dBeh = VavCalibration.CAM_X - fuse.vertices[b];
            float qd = fuse.vertices[b + 6];
            if (Math.abs(dBeh - 0.58) < 0.25 && qd < sweetDepth) {
                sweetDepth = qd;
            }
            if (dBeh > 1.45 && fuse.vertices[b + 4] > 0.0f && qd > farDepth) {
                farDepth = qd;
            }
            if (dBeh < 0.28 && fuse.vertices[b + 4] > 0.0f && qd > nearDepth) {
                nearDepth = qd;
            }
        }
        check(sweetDepth < 0.20f, "fuse qDepth sweet spot < 0.20, got " + sweetDepth);
        check(farDepth > 0.70f, "fuse qDepth far edge > 0.70, got " + farDepth);
        check(nearDepth > 0.45f, "fuse qDepth bumper edge > 0.45, got " + nearDepth);

        for (int i = 0; i < wedge.vertexCount; i++) {
            int b = i * VavMesh.WEDGE_FLOATS_PER_VERT;
            float uN = wedge.vertices[b + 2];
            float vN = wedge.vertices[b + 3];
            float alpha = wedge.vertices[b + 4];
            check(uN >= 0.0f && uN <= 1.0f, "wedge uN in [0,1]");
            check(vN >= 0.0f && vN <= 1.0f, "wedge vN in [0,1]");
            check(alpha >= 0.0f && alpha <= 0.781f, "wedge alpha in [0,0.78]");
        }

        // Verify all emitted triangles have interior content and low midpoint projection error
        double maxErrU = 0.0;
        double maxErrV = 0.0;
        double[] uvExact = new double[2];
        for (int t = 0; t < fuse.indexCount; t += 3) {
            int i0 = fuse.indices[t] & 0xFFFF;
            int i1 = fuse.indices[t + 1] & 0xFFFF;
            int i2 = fuse.indices[t + 2] & 0xFFFF;
            check(i0 < fuse.vertexCount && i1 < fuse.vertexCount && i2 < fuse.vertexCount, "valid tri idx");
            int b0 = i0 * VavMesh.FUSE_FLOATS_PER_VERT;
            int b1 = i1 * VavMesh.FUSE_FLOATS_PER_VERT;
            int b2 = i2 * VavMesh.FUSE_FLOATS_PER_VERT;

            float a0 = fuse.vertices[b0 + 4], a1 = fuse.vertices[b1 + 4], a2 = fuse.vertices[b2 + 4];
            float m0 = fuse.vertices[b0 + 5], m1 = fuse.vertices[b1 + 5], m2 = fuse.vertices[b2 + 5];
            check(a0 >= 0.01f || a1 >= 0.01f || a2 >= 0.01f, "fuse tri has visible alpha");
            check(m0 > 0.0f || m1 > 0.0f || m2 > 0.0f, "fuse tri has above-bumper margin");

            // Check triangle centroid interpolation against exact projection on interior triangles
            if (a0 > 0.01f && a1 > 0.01f && a2 > 0.01f) {
                double xc = (fuse.vertices[b0] + fuse.vertices[b1] + fuse.vertices[b2]) / 3.0;
                double yc = (fuse.vertices[b0 + 1] + fuse.vertices[b1 + 1] + fuse.vertices[b2 + 1]) / 3.0;
                if (VavCalibration.projectGroundToImage(xc, yc, uvExact)) {
                    double ui = ((fuse.vertices[b0 + 2] + fuse.vertices[b1 + 2] + fuse.vertices[b2 + 2]) / 3.0) * VavCalibration.IMG_W;
                    double vi = (1.0 - (fuse.vertices[b0 + 3] + fuse.vertices[b1 + 3] + fuse.vertices[b2 + 3]) / 3.0) * VavCalibration.IMG_H;
                    maxErrU = Math.max(maxErrU, Math.abs(uvExact[0] - ui));
                    maxErrV = Math.max(maxErrV, Math.abs(uvExact[1] - vi));
                }
            }
        }
        check(maxErrU < 1.2, "fuse mesh maxErrU < 1.2 px, got " + maxErrU);
        check(maxErrV < 0.6, "fuse mesh maxErrV < 0.6 px, got " + maxErrV);

        // Verify toroidal active window centered at (+0.70, 0) covers all 4 VAV corners with >= 4 cells clear margin
        double worldSize = 14.08;
        double activeHalf = 6.6;
        double cellM = worldSize / 64.0; // 0.22 m
        double[] cX = { VavMesh.VAV_X_MIN, VavMesh.VAV_X_MAX };
        double[] cY = { -VavMesh.VAV_Y_HALF, VavMesh.VAV_Y_HALF };
        double maxRadius = 0.0;
        for (int ix = 0; ix < 2; ix++) {
            for (int iy = 0; iy < 2; iy++) {
                double d = Math.hypot(cX[ix] - 0.70, cY[iy]);
                if (d > maxRadius) maxRadius = d;
            }
        }
        check(maxRadius <= 6.05 && maxRadius < activeHalf, "toroidal radius <= 6.05 < 6.6: " + maxRadius);
        int activeCells = (int) Math.ceil((2.0 * activeHalf) / cellM);
        check(64 - activeCells >= 4, "toroidal clear margin >= 4 cells: " + (64 - activeCells));

        // Verify pitch-offset mesh caching & bounds across +-2.0 deg trim
        check(VavMesh.forPitchOffset(0.0) == mesh, "VavMesh.forPitchOffset(0.0) returns singleton get()");
        VavMesh meshP2 = VavMesh.forPitchOffset(2.0);
        check(meshP2 == VavMesh.forPitchOffset(2.0), "VavMesh.forPitchOffset(+2.0) cached");
        VavMesh meshM2 = VavMesh.forPitchOffset(-2.0);
        check(meshM2 == VavMesh.forPitchOffset(-2.0), "VavMesh.forPitchOffset(-2.0) cached");
        check(meshP2.fuse.indexCount > 100 && meshP2.wedge.indexCount > 50,
                "pitch +2.0 non-empty mesh: fuse=" + meshP2.fuse.indexCount + " wedge=" + meshP2.wedge.indexCount);
        check(meshM2.fuse.indexCount > 100 && meshM2.wedge.indexCount > 50,
                "pitch -2.0 non-empty mesh: fuse=" + meshM2.fuse.indexCount + " wedge=" + meshM2.wedge.indexCount);

        System.out.println(String.format("HostTests: VavMesh OK (fuse=%d idx, wedge=%d idx, errU=%.2fpx, errV=%.2fpx, r=%.2fm)",
                fuse.indexCount, wedge.indexCount, maxErrU, maxErrV, maxRadius));
    }

    private static void testVavCalibrationProjection() {
        double[] uvL = new double[2];
        double[] uvM = new double[2];
        double[] uvR = new double[2];

        double x1m = -VavCalibration.REAR_OVERHANG_M - 1.0;
        check(VavCalibration.projectGroundToImage(x1m, +1.0, uvL), "1m left visible");
        check(VavCalibration.projectGroundToImage(x1m, 0.0, uvM), "1m mid visible");
        check(VavCalibration.projectGroundToImage(x1m, -1.0, uvR), "1m right visible");

        check(uvL[0] < VavCalibration.CX && uvR[0] > VavCalibration.CX, "mirror horizontal convention at 1m");
        double span1m = uvR[0] - uvL[0];
        check(span1m > 500.0 && span1m < 640.0, "1m 2.0m-span plausible: " + span1m);
        check(uvM[1] > 380.0 && uvM[1] < 450.0, "1m vertical coord plausible: " + uvM[1]);

        double[] uvMPlus2 = new double[2];
        check(VavCalibration.projectGroundToImage(x1m, 0.0, 2.0, uvMPlus2), "1m mid (+2.0 pitch) visible");
        check(uvMPlus2[1] < uvM[1] - 5.0, "+2.0 deg downward camera pitch shifts ground pixel higher in image: "
                + uvMPlus2[1] + " vs " + uvM[1]);

        double xHalf = -VavCalibration.REAR_OVERHANG_M - 0.5;
        check(VavCalibration.projectGroundToImage(xHalf, 0.0, uvM), "0.5m mid visible");
        check(uvM[1] > 500.0 && uvM[1] < 580.0, "0.5m vertical coord plausible: " + uvM[1]);

        double xFar = -VavCalibration.REAR_OVERHANG_M - 2.5;
        check(VavCalibration.projectGroundToImage(xFar, 0.0, uvM), "2.5m mid visible");
        check(uvM[1] > 240.0 && uvM[1] < 310.0, "2.5m vertical coord plausible: " + uvM[1]);

        // Verify exact 4-wheel Ackermann steer-angle solver accuracy (< 0.01 deg error)
        double[] deltas = new double[] { 15.0, 25.0, 35.0 };
        for (int i = 0; i < deltas.length; i++) {
            double d = deltas[i];
            double R = VavCalibration.WHEELBASE_M / Math.tan(Math.toRadians(d));
            double vRear = 2.5;
            double vFront = vRear * 0.5 * (Math.hypot(R - 0.5 * VavCalibration.TRACK_M, VavCalibration.WHEELBASE_M)
                    + Math.hypot(R + 0.5 * VavCalibration.TRACK_M, VavCalibration.WHEELBASE_M)) / R;
            double solved = VavCalibration.solveAckermannSteerDeg(vRear, vFront);
            checkClose(solved, d, 0.01, "solveAckermannSteerDeg for delta=" + d);
        }
    }

    private static void testOdometrySyntheticAndTroughReversal() {
        OdometryTracker odom = new OdometryTracker();
        CanSignals.Snapshot snap = new CanSignals.Snapshot();

        // 1) Forward 1.0 s at 3.6 kph (1.0 m/s) with +200 deg SAS (LEFT/CCW)
        snap.gear = 5;
        snap.sasDeg = 200.0;
        snap.whlRl = 3.6;
        snap.whlRr = 3.6;
        for (int i = 0; i <= 10; i++) {
            odom.onTelemetry(CanSignals.FN_WHL_SPD11, snap, 1000L + i * 100L);
        }
        OdometryTracker.Pose p1 = new OdometryTracker.Pose();
        odom.poseAt(2000L, p1);
        check(p1.x > 0.90 && p1.x < 1.05, "fwd x ~ 1m: " + p1.x);
        check(p1.y > 0.0 && p1.psi > 0.05, "+SAS in D turns left (+y, +psi)");

        // 2) Rolling D -> N -> R transition while coasting down before trough -> reversal
        snap.gear = 6;
        snap.whlRl = 0.8;
        snap.whlRr = 0.8;
        odom.onTelemetry(CanSignals.FN_WHL_SPD11, snap, 2100L);
        double xBeforeStop = p1.x;
        odom.latest(p1);
        check(p1.x > xBeforeStop, "coasting in N keeps forward motion until stopped");

        snap.gear = 7;
        snap.whlRl = 0.30;
        snap.whlRr = 0.30;
        odom.onTelemetry(CanSignals.FN_WHL_SPD11, snap, 2200L);
        odom.latest(p1);
        check(p1.x > xBeforeStop, "rolling R shift above trough (0.30 kph decel) still moves forward");

        // Trough reached (<= 0.15 kph) -> reverses
        snap.whlRl = 0.10;
        snap.whlRr = 0.10;
        odom.onTelemetry(CanSignals.FN_WHL_SPD11, snap, 2300L);
        double xAtTrough = 0.0;
        odom.latest(p1);
        xAtTrough = p1.x;
        snap.sasDeg = 0.0;
        snap.whlRl = 3.6;
        snap.whlRr = 3.6;
        odom.onTelemetry(CanSignals.FN_WHL_SPD11, snap, 2400L);
        for (int i = 1; i <= 10; i++) {
            odom.onTelemetry(CanSignals.FN_WHL_SPD11, snap, 2400L + i * 100L);
        }
        odom.poseAt(2900L, p1);
        check(p1.x < xAtTrough - 0.35, "reverse after trough decreases x & poseAt interpolates");
        System.out.println("HostTests: calibration + odometry unit checks OK");
    }

    private static void testOdometryHighTroughAndPlateauReversal() {
        OdometryTracker.Pose p = new OdometryTracker.Pose();

        // 1) 20261130_230529.mp4 failure pattern: rolling D -> R shift with trough at 0.50 kph (> 0.40!)
        OdometryTracker o1 = new OdometryTracker();
        CanSignals.Snapshot s1 = new CanSignals.Snapshot();
        s1.gear = 5;
        s1.sasDeg = 0.0;
        double[] dSpds = { 0.1, 1.0, 1.3 };
        for (int i = 0; i < dSpds.length; i++) {
            s1.whlRl = s1.whlRr = dSpds[i];
            o1.onTelemetry(CanSignals.FN_WHL_SPD11, s1, i * 250L);
        }
        s1.gear = 7;
        double[] rSpds = { 1.3, 0.9, 0.6, 0.5, 1.0, 1.7, 1.6, 1.1 };
        double xPeak = 0.0;
        for (int i = 0; i < rSpds.length; i++) {
            s1.whlRl = s1.whlRr = rSpds[i];
            o1.onTelemetry(CanSignals.FN_WHL_SPD11, s1, 750L + i * 250L);
            o1.latest(p);
            if (p.x > xPeak) xPeak = p.x;
        }
        o1.latest(p);
        check(p.x < xPeak - 0.15, "0.5 kph trough rebound reverses direction instead of staying locked: peak=" + xPeak + " end=" + p.x);

        // 2) Niro EV low-speed reversal plateau (0.28 -> 0.25 kph held >= 220ms before bounce)
        OdometryTracker o2 = new OdometryTracker();
        CanSignals.Snapshot s2 = new CanSignals.Snapshot();
        s2.gear = 5;
        s2.sasDeg = 0.0;
        s2.whlRl = s2.whlRr = 1.0;
        o2.onTelemetry(CanSignals.FN_WHL_SPD11, s2, 1000L);
        o2.onTelemetry(CanSignals.FN_WHL_SPD11, s2, 1200L);
        s2.gear = 7;
        s2.whlRl = s2.whlRr = 0.28;
        o2.onTelemetry(CanSignals.FN_WHL_SPD11, s2, 1300L);
        o2.latest(p);
        check(p.directionUncertain && p.reversalCount == 0,
                "rolling D->R pre-flip sets directionUncertain=true, reversalCount=0");
        s2.whlRl = s2.whlRr = 0.25;
        o2.onTelemetry(CanSignals.FN_WHL_SPD11, s2, 1400L);
        o2.onTelemetry(CanSignals.FN_WHL_SPD11, s2, 1550L); // lowDur=250ms >= 220ms -> flip
        o2.latest(p);
        check(!p.directionUncertain && p.reversalCount == 1,
                "plateau flip clears directionUncertain and increments reversalCount=1");
        double xAtFlip = p.x;
        s2.whlRl = s2.whlRr = 1.2;
        o2.onTelemetry(CanSignals.FN_WHL_SPD11, s2, 1750L);
        o2.onTelemetry(CanSignals.FN_WHL_SPD11, s2, 1950L);
        o2.latest(p);
        check(p.x < xAtFlip - 0.05, "0.25 kph 250ms plateau flips to reverse cleanly: flip=" + xAtFlip + " after=" + p.x);
        o2.reset();
        o2.latest(p);
        check(!p.directionUncertain && p.reversalCount == 0, "reset() clears reversalCount and directionUncertain");

        // 3) Hard anti-lock safety timeout (1800ms) even if speed stays non-decreasing at 0.9 kph
        OdometryTracker o3 = new OdometryTracker();
        CanSignals.Snapshot s3 = new CanSignals.Snapshot();
        s3.gear = 5;
        s3.sasDeg = 0.0;
        s3.whlRl = s3.whlRr = 0.9;
        o3.onTelemetry(CanSignals.FN_WHL_SPD11, s3, 0L);
        s3.gear = 7;
        for (int i = 1; i <= 10; i++) {
            o3.onTelemetry(CanSignals.FN_WHL_SPD11, s3, i * 300L);
        }
        o3.latest(p);
        double xEnd3 = p.x;
        s3.whlRl = s3.whlRr = 0.9;
        o3.onTelemetry(CanSignals.FN_WHL_SPD11, s3, 3300L);
        o3.onTelemetry(CanSignals.FN_WHL_SPD11, s3, 3600L);
        o3.latest(p);
        check(p.x < xEnd3, "1800ms safety timeout breaks monotonic wrong-sign lock: before=" + xEnd3 + " after=" + p.x);
        System.out.println("HostTests: high-trough + plateau + timeout odometry checks OK");
    }

    private static void testSteerRatioAndWheelDiffFusion() {
        checkClose(VavCalibration.STEER_RATIO, 13.3, 1e-6, "Niro EV DE steer ratio == 13.3");
        checkClose(VavCalibration.REAR_TRACK_M, 1.580, 1e-6, "Niro EV DE rear track == 1.580");
        checkClose(VavCalibration.EFFECTIVE_REAR_TRACK_M, 1.515, 1e-6, "Niro EV DE effective rear track == 1.515");

        OdometryTracker.Pose p = new OdometryTracker.Pose();
        double dtSec = 0.1;
        double vKph = 3.6;
        double vMps = -vKph / 3.6; // -1.0 m/s in reverse
        double sasDeg = -400.0;
        double omegaSas = (vMps / VavCalibration.WHEELBASE_M)
                * Math.tan(Math.toRadians(sasDeg / VavCalibration.STEER_RATIO));

        // 1) Pure Ackermann baseline with identical left/right rear wheel speeds (gate off)
        OdometryTracker oEqual = new OdometryTracker();
        CanSignals.Snapshot sEq = new CanSignals.Snapshot();
        sEq.gear = 7;
        sEq.sasDeg = sasDeg;
        sEq.whlRl = vKph;
        sEq.whlRr = vKph;
        for (int i = 0; i <= 10; i++) {
            oEqual.onTelemetry(CanSignals.FN_WHL_SPD11, sEq, 1000L + i * 100L);
        }
        oEqual.latest(p);
        checkClose(p.psi, omegaSas * 1.0, 1e-4, "equal rear wheels stay pure Ackermann");

        // 2) Sharp turn with realistic ~12.5:1 rear-wheel differential activates gated complementary fusion
        double omegaTrue = (vMps / VavCalibration.WHEELBASE_M)
                * Math.tan(Math.toRadians(sasDeg / 12.5));
        double dV_kph = -omegaTrue * VavCalibration.EFFECTIVE_REAR_TRACK_M * 3.6; // (whlRr - whlRl) in reverse
        OdometryTracker oFused = new OdometryTracker();
        CanSignals.Snapshot sFused = new CanSignals.Snapshot();
        sFused.gear = 7;
        sFused.sasDeg = sasDeg;
        sFused.whlRl = vKph - 0.5 * dV_kph;
        sFused.whlRr = vKph + 0.5 * dV_kph;
        for (int i = 0; i <= 10; i++) {
            oFused.onTelemetry(CanSignals.FN_WHL_SPD11, sFused, 1000L + i * 100L);
        }
        oFused.latest(p);
        double psiSasOnly = omegaSas * 1.0;
        double psiWhlOnly = omegaTrue * 1.0;
        check(p.psi > psiSasOnly + 0.005 && p.psi < psiWhlOnly,
                "wheel-diff fusion blends between pure SAS and true wheel yaw: psi=" + p.psi
                        + " sas=" + psiSasOnly + " whl=" + psiWhlOnly);

        // 3) Outlier/wheel-slip differential rejected by sanity gate -> falls back to pure Ackermann
        OdometryTracker oSlip = new OdometryTracker();
        CanSignals.Snapshot sSlip = new CanSignals.Snapshot();
        sSlip.gear = 7;
        sSlip.sasDeg = sasDeg;
        sSlip.whlRl = 1.0;
        sSlip.whlRr = 6.0; // wrong sign/huge slip outlier vs omegaSas > 0
        double omegaSlipSas = (( -3.5 / 3.6) / VavCalibration.WHEELBASE_M)
                * Math.tan(Math.toRadians(sasDeg / VavCalibration.STEER_RATIO));
        for (int i = 0; i <= 10; i++) {
            oSlip.onTelemetry(CanSignals.FN_WHL_SPD11, sSlip, 1000L + i * 100L);
        }
        oSlip.latest(p);
        checkClose(p.psi, omegaSlipSas * 1.0, 1e-4, "slip/outlier wheel differential rejected by sanity gate");

        // 4) Low-speed creep (< 1.2 kph) keeps wheel-diff gate off -> pure Ackermann
        OdometryTracker oCreep = new OdometryTracker();
        CanSignals.Snapshot sCreep = new CanSignals.Snapshot();
        sCreep.gear = 7;
        sCreep.sasDeg = sasDeg;
        sCreep.whlRl = 0.90;
        sCreep.whlRr = 0.70;
        double omegaCreepSas = ((-0.80 / 3.6) / VavCalibration.WHEELBASE_M)
                * Math.tan(Math.toRadians(sasDeg / VavCalibration.STEER_RATIO));
        for (int i = 0; i <= 10; i++) {
            oCreep.onTelemetry(CanSignals.FN_WHL_SPD11, sCreep, 1000L + i * 100L);
        }
        oCreep.latest(p);
        checkClose(p.psi, omegaCreepSas * 1.0, 1e-4, "low-speed creep (<1.2 kph) uses pure Ackermann");
        System.out.println("HostTests: steer ratio 13.3 + gated wheel-diff fusion OK");
    }

    private static void testOnlineSteerCalibratorAndTuning() throws Exception {
        OnlineSteerCalibrator cal = new OnlineSteerCalibrator();
        checkClose(cal.effectiveSteerRatio(), VavCalibration.STEER_RATIO, 1e-6, "initial cal ratio == 13.3");
        checkClose(cal.effectiveSasOffsetDeg(), 0.0, 1e-6, "initial sas offset == 0.0");
        check(!cal.hasLearnedRatio(), "initially hasLearnedRatio == false");

        CanSignals.Snapshot s = new CanSignals.Snapshot();
        // 1) Straight-driving SAS zero-offset learning (true offset = -1.5 deg)
        s.gear = 5;
        s.sasSpd = 0;
        s.sasDeg = -1.5;
        s.whlRl = 20.0;
        s.whlRr = 20.0;
        for (int i = 0; i < 80; i++) {
            cal.onTelemetry(CanSignals.FN_WHL_SPD11, s);
        }
        check(cal.offsetSamples() == 80, "80 straight samples recorded: " + cal.offsetSamples());
        check(Math.abs(cal.effectiveSasOffsetDeg() - (-1.5)) <= 0.25,
                "SAS zero offset converged near -1.5: " + cal.effectiveSasOffsetDeg());

        // 2) Highway turning samples MUST be ignored by parking steer ratio learner
        s.gear = 5;
        s.sasSpd = 20;
        double hwDeltaRad = Math.toRadians(200.0 / 15.0);
        double hwDiffKph = Math.tan(hwDeltaRad) * 65.0 * (VavCalibration.REAR_TRACK_M / VavCalibration.WHEELBASE_M);
        s.sasDeg = 200.0 - 1.5;
        s.whlRl = 65.0 - 0.5 * hwDiffKph;
        s.whlRr = 65.0 + 0.5 * hwDiffKph;
        for (int i = 0; i < 20; i++) {
            cal.onTelemetry(CanSignals.FN_WHL_SPD11, s);
        }
        check(cal.ratioSamples() == 0, "highway turning ignored for parking steer ratio");

        // 2b) City-corner turning (D-gear 8..14 kph or shallow |SAS| < 180) MUST be ignored for steer ratio
        CanSignals.Snapshot sCity = new CanSignals.Snapshot();
        sCity.sasSpd = 12;
        double[][] cityCases = new double[][] {
                { 10.0, 130.0 },
                { 9.0, 210.0 },
                { 5.0, 140.0 }
        };
        for (int i = 0; i < cityCases.length; i++) {
            double vk = cityCases[i][0];
            double sasTrue = cityCases[i][1];
            double deltaRad = Math.toRadians(sasTrue / 14.2);
            double dv = Math.tan(deltaRad) * vk * (VavCalibration.REAR_TRACK_M / VavCalibration.WHEELBASE_M);
            sCity.gear = 5;
            sCity.sasDeg = sasTrue - 1.5;
            sCity.whlRl = vk - 0.5 * dv;
            sCity.whlRr = vk + 0.5 * dv;
            for (int k = 0; k < 15; k++) {
                cal.onTelemetry(CanSignals.FN_WHL_SPD11, sCity);
            }
        }
        check(cal.ratioSamples() == 0, "city corners (8-14 kph or |SAS| < 180) rejected from ratio learning");

        // 3) Slip / rapid-whip / opposite-sign outliers MUST be rejected
        s.gear = 7;
        s.whlRl = 4.0;
        s.whlRr = 6.0; // delta > 0
        s.sasDeg = -300.0; // opposite sign
        s.sasSpd = 20;
        cal.onTelemetry(CanSignals.FN_WHL_SPD11, s);
        s.sasDeg = 300.0;
        s.sasSpd = 300; // rapid wheel spin
        cal.onTelemetry(CanSignals.FN_WHL_SPD11, s);
        s.sasSpd = 10;
        s.sasDeg = 120.0; // rObs too small
        s.whlRl = 2.5;
        s.whlRr = 4.0;
        cal.onTelemetry(CanSignals.FN_WHL_SPD11, s);
        check(cal.ratioSamples() == 0, "outliers rejected cleanly");

        // 4) Low-speed D and R parking turns with true ratio 12.6
        for (int i = 0; i < 60; i++) {
            int g = (i % 2 == 0) ? 5 : 7;
            double trueSas = (i % 3 == 0) ? 350.0 : -320.0;
            double vKph = 4.0;
            double deltaRad = Math.toRadians(trueSas / 12.6);
            double dv = Math.tan(deltaRad) * vKph * (VavCalibration.EFFECTIVE_REAR_TRACK_M / VavCalibration.WHEELBASE_M);
            s.gear = g;
            s.sasSpd = 12;
            s.sasDeg = trueSas + (-1.5);
            s.whlRl = vKph - 0.5 * dv;
            s.whlRr = vKph + 0.5 * dv;
            cal.onTelemetry(CanSignals.FN_WHL_SPD11, s);
        }
        check(cal.hasLearnedRatio() && cal.ratioSamples() == 60,
                "60 valid parking turns learned: " + cal.ratioSamples());
        check(Math.abs(cal.effectiveSteerRatio() - 12.6) <= 0.20,
                "learned parking steer ratio converged near 12.6: " + cal.effectiveSteerRatio());

        // 5) File persistence round-trip, v=1 -> v=2 migration, & real-car 4-wheel Ackermann learning check
        File tmpCal = new File(System.getProperty("java.io.tmpdir"), "vav_autocal_test_" + System.nanoTime() + ".txt");
        try {
            check(cal.saveToFile(tmpCal), "saveToFile succeeded");
            check(!cal.isDirty(), "dirty cleared after save");
            check(!cal.saveToFile(tmpCal), "second saveToFile without new telemetry returns false");
            OnlineSteerCalibrator loaded = new OnlineSteerCalibrator();
            check(loaded.loadFromFile(tmpCal), "loadFromFile succeeded");
            check(!loaded.isDirty(), "dirty clean after load");
            checkClose(loaded.effectiveSteerRatio(), cal.effectiveSteerRatio(), 1e-3, "round-trip steerRatio matches");
            checkClose(loaded.effectiveSasOffsetDeg(), cal.effectiveSasOffsetDeg(), 1e-3, "round-trip sasOffset matches");
            check(loaded.ratioSamples() == cal.ratioSamples() && loaded.offsetSamples() == cal.offsetSamples(),
                    "round-trip sample counts match");

            // v=1 -> v=2 migration: reset stale biased ratio while preserving learned sas_offset_deg
            java.io.FileOutputStream mfos = new java.io.FileOutputStream(tmpCal);
            try {
                mfos.write("v=1\nsteer_ratio=13.5900\nratio_samples=944\nsas_offset_deg=-0.7200\noffset_samples=2979\n".getBytes("US-ASCII"));
            } finally {
                mfos.close();
            }
            OnlineSteerCalibrator mig = new OnlineSteerCalibrator();
            check(mig.loadFromFile(tmpCal), "v1 migration load succeeded");
            check(mig.ratioSamples() == 0, "v1 ratio_samples reset to 0: " + mig.ratioSamples());
            checkClose(mig.effectiveSteerRatio(), VavCalibration.STEER_RATIO, 1e-6, "v1 biased steer_ratio reset to 13.3");
            check(mig.offsetSamples() == 2979, "v1 offset_samples preserved: " + mig.offsetSamples());
            checkClose(mig.effectiveSasOffsetDeg(), -0.72, 1e-4, "v1 sas_offset_deg preserved");
            check(mig.isDirty(), "v1 migration marks dirty to persist v2");
            check(mig.saveToFile(tmpCal), "migrated saveToFile writes v2");
            OnlineSteerCalibrator migReload = new OnlineSteerCalibrator();
            check(migReload.loadFromFile(tmpCal) && !migReload.isDirty(), "reloading v2 stays clean");
        } finally {
            if (tmpCal.exists()) tmpCal.delete();
        }

        // Rapid whip sasSpd=40 (>20) and slow braking-tail (v=1.25 kph) must be rejected;
        // steady deep-lock low-speed (v=1.60, sas=470) with 4-wheel Ackermann must learn accurately
        OnlineSteerCalibrator c4w = new OnlineSteerCalibrator();
        CanSignals.Snapshot s4 = new CanSignals.Snapshot();
        s4.gear = 7;
        s4.sasDeg = 470.0;
        s4.sasSpd = 40;
        s4.whlRl = 1.8;
        s4.whlRr = 2.6;
        c4w.onTelemetry(CanSignals.FN_WHL_SPD11, s4);
        check(c4w.ratioSamples() == 0, "sasSpd=40 (>20) whip rejected");

        double delta4Rad = Math.toRadians(470.0 / 13.3);
        double rAck = VavCalibration.WHEELBASE_M / Math.tan(delta4Rad);
        double vTail = 1.25;
        s4.sasSpd = 0;
        s4.whlRl = vTail * (rAck - 0.5 * VavCalibration.EFFECTIVE_REAR_TRACK_M) / rAck;
        s4.whlRr = vTail * (rAck + 0.5 * VavCalibration.EFFECTIVE_REAR_TRACK_M) / rAck;
        c4w.onTelemetry(CanSignals.FN_WHL_SPD11, s4);
        check(c4w.ratioSamples() == 0, "braking-tail v=1.25 kph (<1.50 kph) rejected");

        double v4 = 1.60;
        s4.sasSpd = 0;
        s4.whlRl = v4 * (rAck - 0.5 * VavCalibration.EFFECTIVE_REAR_TRACK_M) / rAck;
        s4.whlRr = v4 * (rAck + 0.5 * VavCalibration.EFFECTIVE_REAR_TRACK_M) / rAck;
        double rFrontIn = Math.hypot(rAck - 0.5 * VavCalibration.TRACK_M, VavCalibration.WHEELBASE_M);
        double rFrontOut = Math.hypot(rAck + 0.5 * VavCalibration.TRACK_M, VavCalibration.WHEELBASE_M);
        s4.whlFl = v4 * rFrontIn / rAck;
        s4.whlFr = v4 * rFrontOut / rAck;
        for (int i = 0; i < 40; i++) {
            c4w.onTelemetry(CanSignals.FN_WHL_SPD11, s4);
        }
        check(c4w.ratioSamples() == 40, "deep-lock low-speed 4-wheel samples accepted: " + c4w.ratioSamples());
        check(Math.abs(c4w.effectiveSteerRatio() - 13.3) <= 0.10,
                "4-wheel Ackermann calibration accurate near 13.3: " + c4w.effectiveSteerRatio());

        // Real-car v0.5.10, v0.5.11, and v0.5.12 parking telemetry CSV replay checks (if USB mounted on host, read-only)
        File[] parkCsvs = new File[] {
                new File("J:\\VAV_PROBE\\session-20261201-232024-491-006\\telemetry.csv"),
                new File("I:\\VAV_PROBE\\session-20261202-174558-681-002\\telemetry.csv"),
                new File("I:\\VAV_PROBE\\session-20261202-211211-076-004\\telemetry.csv"),
                new File("I:\\VAV_PROBE\\session-20261202-211331-594-006\\telemetry.csv"),
                new File("I:\\VAV_PROBE\\session-20261202-212050-345-014\\telemetry.csv"),
                new File("I:\\VAV_PROBE\\session-20261202-212217-305-015\\telemetry.csv")
        };
        for (int ci = 0; ci < parkCsvs.length; ci++) {
            File parkCsv = parkCsvs[ci];
            if (!parkCsv.isFile()) continue;
            OnlineSteerCalibrator pCal = new OnlineSteerCalibrator();
            CanSignals.Snapshot ps = new CanSignals.Snapshot();
            java.io.BufferedReader br = new java.io.BufferedReader(new java.io.InputStreamReader(new FileInputStream(parkCsv), "UTF-8"));
            try {
                br.readLine(); // header
                String line;
                while ((line = br.readLine()) != null) {
                    String[] cols = line.split(",", -1);
                    if (cols.length < 9) continue;
                    if (cols[2].length() > 0 && !"-1".equals(cols[2])) ps.gear = Integer.parseInt(cols[2]);
                    if (cols[3].length() > 0) ps.whlFl = Double.parseDouble(cols[3]);
                    if (cols[4].length() > 0) ps.whlFr = Double.parseDouble(cols[4]);
                    if (cols[5].length() > 0) ps.whlRl = Double.parseDouble(cols[5]);
                    if (cols[6].length() > 0) ps.whlRr = Double.parseDouble(cols[6]);
                    if (cols[7].length() > 0) ps.sasDeg = Double.parseDouble(cols[7]);
                    if (cols[8].length() > 0 && !"-1".equals(cols[8])) ps.sasSpd = Integer.parseInt(cols[8]);
                    if ("0x29".equals(cols[1])) {
                        pCal.onTelemetry(CanSignals.FN_WHL_SPD11, ps);
                    }
                }
            } finally {
                br.close();
            }
            check(pCal.ratioSamples() >= 25, "real-car parking CSV samples >= 25 (" + parkCsv.getParentFile().getName() + "): " + pCal.ratioSamples());
            check(pCal.effectiveSteerRatio() >= 13.10 && pCal.effectiveSteerRatio() <= 13.40,
                    "real-car parking CSV converged unbiased near 13.3 (" + parkCsv.getParentFile().getName() + "): " + pCal.effectiveSteerRatio());
            System.out.println("HostTests: real-car parking CSV OnlineSteerCalibrator OK (" + parkCsv.getParentFile().getName() + ": " + pCal.summary() + ")");
        }

        // 6) Real-car HSCAN capture replay check (if present on host)
        File hscan = new File("G:\\github\\HKG_headunit_vess\\log\\HKG_VESS\\rec-20261109-082413.hscan");
        if (hscan.isFile()) {
            final OnlineSteerCalibrator realCal = new OnlineSteerCalibrator();
            CanSignals realSig = new CanSignals();
            realSig.setSink(new CanSignals.TelemetrySink() {
                @Override
                public void onRelevantRecord(int fn, CanSignals.Snapshot snap, long tMs) {
                    realCal.onTelemetry(fn, snap);
                }
            });
            HscanFramer realFramer = new HscanFramer(realSig);
            DataInputStream dis = new DataInputStream(new FileInputStream(hscan));
            byte[] hdr = new byte[12];
            byte[] chunk = new byte[4096];
            try {
                while (true) {
                    try {
                        dis.readFully(hdr);
                    } catch (EOFException eof) {
                        break;
                    }
                    long dt = 0;
                    for (int i = 0; i < 8; i++) dt |= (hdr[i] & 0xFFL) << (8 * i);
                    int len = (hdr[8] & 0xFF)
                            | ((hdr[9] & 0xFF) << 8)
                            | ((hdr[10] & 0xFF) << 16)
                            | ((hdr[11] & 0xFF) << 24);
                    if (chunk.length < len) chunk = new byte[len];
                    dis.readFully(chunk, 0, len);
                    realFramer.feed(chunk, 0, len, dt);
                }
            } finally {
                dis.close();
            }
            check(realCal.ratioSamples() == 0, "highway HSCAN excluded from parking steer ratio");
            check(realCal.offsetSamples() > 50, "real HSCAN learned straight SAS offset samples: " + realCal.offsetSamples());
            check(Math.abs(realCal.effectiveSasOffsetDeg()) < 2.5,
                    "real HSCAN SAS zero offset plausible: " + realCal.effectiveSasOffsetDeg());
            System.out.println("HostTests: real-car HSCAN OnlineSteerCalibrator OK (" + realCal.summary() + ")");
        }

        // 7) OdometryTracker.configure(): wheelDiff=0 vs 0.70 & sasOffset removal
        OdometryTracker.Pose p0 = new OdometryTracker.Pose();
        OdometryTracker.Pose p70 = new OdometryTracker.Pose();
        double baseV = 4.0;
        double sDeg = -360.0;
        double omTrue = ((-baseV / 3.6) / VavCalibration.WHEELBASE_M) * Math.tan(Math.toRadians(sDeg / 12.2));
        double dvTrue = -omTrue * VavCalibration.EFFECTIVE_REAR_TRACK_M * 3.6;

        OdometryTracker o0 = new OdometryTracker();
        o0.configure(13.3, 0.0, 0.0);
        OdometryTracker o70 = new OdometryTracker();
        o70.configure(13.3, 0.0, 0.70);
        CanSignals.Snapshot st = new CanSignals.Snapshot();
        st.gear = 7;
        st.sasDeg = sDeg;
        st.whlRl = baseV - 0.5 * dvTrue;
        st.whlRr = baseV + 0.5 * dvTrue;
        for (int i = 0; i <= 10; i++) {
            o0.onTelemetry(CanSignals.FN_WHL_SPD11, st, 1000L + i * 100L);
            o70.onTelemetry(CanSignals.FN_WHL_SPD11, st, 1000L + i * 100L);
        }
        o0.latest(p0);
        o70.latest(p70);
        double expectedPure0 = ((-baseV / 3.6) / VavCalibration.WHEELBASE_M)
                * Math.tan(Math.toRadians(sDeg / 13.3)) * 1.0;
        checkClose(p0.psi, expectedPure0, 1e-4, "wheelDiffWeight=0 disables wheel diff blend");
        check(p70.psi > p0.psi + 0.01 && p70.psi < omTrue,
                "wheelDiffWeight=0.70 pulls yaw strongly toward wheel diff");

        // Straight-line zero-offset removal test
        OdometryTracker oZero = new OdometryTracker();
        oZero.configure(13.3, -1.5, 0.45);
        CanSignals.Snapshot sz = new CanSignals.Snapshot();
        sz.gear = 7;
        sz.sasDeg = -1.5;
        sz.whlRl = 3.6;
        sz.whlRr = 3.6;
        for (int i = 0; i <= 10; i++) {
            oZero.onTelemetry(CanSignals.FN_WHL_SPD11, sz, 1000L + i * 100L);
        }
        oZero.latest(p0);
        checkClose(p0.psi, 0.0, 1e-6, "sasOffsetDeg=-1.5 cancels -1.5 deg straight SAS drift");
        System.out.println("HostTests: OnlineSteerCalibrator + tuning knobs OK");
    }

    private static void testRun3HscanOdometryReplay() throws Exception {
        File hscan = new File("J:\\VAV_PROBE\\session-20261129-220322\\hscan.bin");
        if (!hscan.isFile()) {
            System.out.println("HostTests: Run #3 hscan.bin not mounted, skipping closed-loop replay");
            return;
        }
        final OdometryTracker odom = new OdometryTracker();
        CanSignals sig = new CanSignals();
        sig.setSink(new CanSignals.TelemetrySink() {
            @Override
            public void onRelevantRecord(int fn, CanSignals.Snapshot snap, long tMs) {
                odom.onTelemetry(fn, snap, tMs);
            }
        });
        HscanFramer framer = new HscanFramer(sig);
        DataInputStream dis = new DataInputStream(new FileInputStream(hscan));
        byte[] hdr = new byte[12];
        byte[] chunk = new byte[4096];
        try {
            while (true) {
                try {
                    dis.readFully(hdr);
                } catch (EOFException eof) {
                    break;
                }
                long dt = 0;
                for (int i = 0; i < 8; i++) dt |= (hdr[i] & 0xFFL) << (8 * i);
                int len = (hdr[8] & 0xFF)
                        | ((hdr[9] & 0xFF) << 8)
                        | ((hdr[10] & 0xFF) << 16)
                        | ((hdr[11] & 0xFF) << 24);
                if (chunk.length < len) chunk = new byte[len];
                dis.readFully(chunk, 0, len);
                framer.feed(chunk, 0, len, dt);
            }
        } finally {
            dis.close();
        }
        OdometryTracker.Pose endPose = new OdometryTracker.Pose();
        odom.latest(endPose);
        double posErr = Math.hypot(endPose.x, endPose.y);
        double psiDeg = Math.toDegrees(endPose.psi);
        check(endPose.cumDistM >= 15.5 && endPose.cumDistM <= 17.0,
                "Run #3 totalDistM ~ 16.2m: " + endPose.cumDistM);
        check(Math.abs(psiDeg) < 1.5, "Run #3 loop-closure |psiDeg| < 1.5: " + psiDeg);
        check(posErr < 0.35, "Run #3 loop-closure posErr < 0.35m: " + posErr);
        System.out.println("HostTests: Run #3 closed-loop HSCAN+Odometry replay OK (dist="
                + String.format("%.2fm", endPose.cumDistM)
                + ", end=(" + String.format("%.3f, %.3f", endPose.x, endPose.y)
                + "), psi=" + String.format("%.2fdeg", psiDeg) + ")");
    }

    private static void testSummaryFormatting() {
        CanSignals sig = new CanSignals();
        byte[] vcuR = new byte[] { 0x00, 0x38, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00 };
        byte[] whl = new byte[] { 0x40, 0x00, 0x40, 0x00, 0x40, 0x00, 0x40, 0x00 }; // 2.0 kph
        byte[] sas = new byte[] { 0x00, 0x00, 0x00, 0x07, 0x00 };
        sig.onRecord(CanSignals.FN_VCU1, vcuR, 0, vcuR.length, 10L);
        sig.onRecord(CanSignals.FN_WHL_SPD11, whl, 0, whl.length, 20L);
        sig.onRecord(CanSignals.FN_SAS11, sas, 0, sas.length, 30L);
        String txt = sig.summaryText();
        check(txt.contains("WHL_SPD11(0x29): count=1 nz=1"), "summary WHL");
        check(txt.contains("gears=7"), "summary gear R=7");
        check("0007".equals(CanSignals.toHex(new byte[] { 0x00, 0x07 }, 0, 2)), "toHex check");
    }

    private static void testBootLoggerAndSessionIds() throws Exception {
        Set<String> ids = new HashSet<String>();
        long sameMs = 1796030000123L;
        for (int i = 0; i < 50; i++) {
            String name = BootLogger.nextSessionDirName(sameMs);
            check(name.startsWith("session-") && name.matches("session-\\d{8}-\\d{6}-\\d{3}-\\d{3}"),
                    "session dir format: " + name);
            check(ids.add(name), "session dir unique within same ms: " + name);
        }

        File tmp = File.createTempFile("vav_boot_test_", ".log");
        try {
            BootLogger.resetForTests(tmp, false);
            BootLogger.log("should_suppress_when_disabled");
            BootLogger.flush(300L);
            check(tmp.length() == 0L, "BootLogger suppresses file writes when disabled");

            BootLogger.logAlways("fatal_line_always");
            BootLogger.flush(500L);
            check(tmp.length() > 0L, "BootLogger logAlways writes even when disabled");

            BootLogger.setFileLoggingEnabled(true);
            BootLogger.log("debug_line_enabled");
            BootLogger.flush(500L);

            byte[] buf = new byte[(int) tmp.length()];
            FileInputStream fis = new FileInputStream(tmp);
            try {
                int n = fis.read(buf);
                check(n == buf.length, "read full temp log");
            } finally {
                fis.close();
            }
            String txt = new String(buf, "UTF-8");
            check(!txt.contains("should_suppress_when_disabled"), "suppressed line absent");
            check(txt.contains("fatal_line_always"), "fatal_line_always present");
            check(txt.contains("debug_line_enabled"), "debug_line_enabled present");
        } finally {
            BootLogger.resetForTests(null, false);
            tmp.delete();
        }
        System.out.println("HostTests: BootLogger + C5 session naming OK");
    }

    private static void testPerfMetricsInstrumentation() {
        PerfMetrics pm = new PerfMetrics();
        pm.initProcessInfo(1234, 8192L, 65536L);

        // P1-1: Arrivals, drops, and fuse vs non-fuse draw times
        for (int i = 0; i < 100; i++) {
            pm.onFrameArrival(i % 5 == 0, 1000L + i * 16L);
            boolean fuse = (i % 10 == 0);
            pm.onRenderFrameStart(1002L + i * 16L, (1002L + i * 16L) * 1000000L);
            pm.onDrawFrameEnd(fuse ? 14000L : 4000L, fuse);
        }
        check(pm.camArrivals() == 100L, "camArrivals == 100");
        check(pm.camDrops() == 20L, "camDrops == 20");
        check(pm.renFrames() == 100L, "renFrames == 100");
        check(pm.fusedFrames() == 10L, "fusedFrames == 10");

        // P1-2: SurfaceTexture timestamp domain + 16.7ms / 33.3ms interval histogram
        long monoBase = 500000000000L;
        for (int i = 0; i < 12; i++) {
            long ts = monoBase + i * 16683333L; // 60Hz NTSC fields
            pm.onSurfaceTextureTimestamp(ts, monoBase - 20000000000L, monoBase + i * 17000000L, monoBase - 5000000000L);
        }
        check("monotonic".equals(pm.tsDomain()), "domain classified as monotonic, got " + pm.tsDomain());
        check(pm.ts10to20msCount() == 11L, "11 intervals in 10..20ms field bucket");
        check(pm.ts20to40msCount() == 0L, "0 intervals in 20..40ms bucket");

        // P1-3 + P1-4: Entry timeline + YUY2 fail -> NV21 retry
        pm.applyEntryMarks(1000L, 1200L, 1280L, 1450L, 1520L);
        pm.markCam0OpenOk(1490L);
        pm.markCam0StartOk(1560L, 20, false);
        pm.markRetryTriggered(2160L, "0frames_600ms");
        pm.markCam0StartOk(2340L, 17, true);
        pm.markFirstAvail(2375L, true);
        pm.setHeapEndKb(9000L);
        pm.setSfStatus("ok:4096");

        String rep = pm.reportSection(5000L);
        check(rep.contains("cam_arrivals=100"), "report has cam_arrivals");
        check(rep.contains("drops=20"), "report has drops=20");
        check(rep.contains("draw_fuse_ms(n=10):"), "report has fuse draw stats");
        check(rep.contains("draw_nonfuse_ms(n=90):"), "report has non-fuse draw stats");
        check(rep.contains("st_ts_domain=monotonic"), "report has ts domain");
        check(rep.contains("b10_20=11"), "report has 10-20ms bucket");
        check(rep.contains("gearR=0 rcOpenIn=200 rcOpenOut=280 rcStartIn=450 rcStartOut=520 cam0OpenOk=490 cam0StartOk=560 firstAvail=1375"),
                "report has timeline: " + rep);
        check(rep.contains("attempt1_fmt=20 ok=false"), "report has failed YUY2 attempt");
        check(rep.contains("retry=true(0frames_600ms) retry_fmt=17 ok=true retryFrameDelayMs=35"),
                "report has NV21 retry success: " + rep);
        check(rep.contains("pid=1234 heap_start_kb=8192 heap_end_kb=9000 heap_max_kb=65536 sf=ok:4096"),
                "report has P1-5 stats");

        String sum = pm.oneLineBootSummary("vav_live_gl", 720, 480, 17, 5000L);
        check(sum.contains("P1_SUM mode=vav_live_gl 720x480 fmt=17"), "summary header");
        check(sum.contains("rToOpen=200") && sum.contains("retry=true"), "summary timeline & retry");
        System.out.println("HostTests: PerfMetrics P1 instrumentation OK");
    }

    private static void testFramePacerAndCanZeroAlloc() {
        // 1) 59.94Hz NTSC (120 fields): every field drained, 60 rendered, 60 skipped, 0 parityResyncs
        FramePacer p59 = new FramePacer();
        long t0 = 100000000000L;
        long step59 = 16683333L;
        int renders59 = 0;
        long prevRendered = -1L;
        for (int i = 0; i < 120; i++) {
            long ts = t0 + i * step59;
            int prev = p59.markArrival();
            check(prev == 0, "59.94Hz single arrival handoff");
            p59.takePending();
            if (p59.shouldRenderTimestamp(ts)) {
                renders59++;
                if (prevRendered > 0L) {
                    double dtMs = (ts - prevRendered) / 1000000.0;
                    checkClose(dtMs, 33.3667, 0.05, "59.94Hz rendered interval ~33.37ms");
                }
                prevRendered = ts;
            }
        }
        check(p59.drainedFrames() == 120L, "59.94Hz 120 fields drained, got " + p59.drainedFrames());
        check(renders59 == 60, "59.94Hz 120 fields -> 60 renders, got " + renders59);
        check(p59.pacedSkips() == 60L, "59.94Hz 60 skips, got " + p59.pacedSkips());
        check(p59.parityResyncs() == 0L, "59.94Hz 0 parityResyncs");

        // 2) 60.00Hz (120 fields -> 60 renders), 50.00Hz PAL (100 fields -> 50 renders), 30Hz (60 frames -> 60 renders)
        FramePacer p60 = new FramePacer();
        int r60 = 0;
        for (int i = 0; i < 120; i++) {
            p60.markArrival();
            p60.takePending();
            if (p60.shouldRenderTimestamp(t0 + i * 16666667L)) r60++;
        }
        check(r60 == 60 && p60.pacedSkips() == 60L, "60.00Hz -> 60 renders, 60 skips, got " + r60);

        FramePacer p50 = new FramePacer();
        int r50 = 0;
        for (int i = 0; i < 100; i++) {
            p50.markArrival();
            p50.takePending();
            if (p50.shouldRenderTimestamp(t0 + i * 20000000L)) r50++;
        }
        check(r50 == 50 && p50.pacedSkips() == 50L, "50.00Hz PAL -> 50 renders, 50 skips, got " + r50);

        FramePacer p30 = new FramePacer();
        int r30 = 0;
        for (int i = 0; i < 60; i++) {
            p30.markArrival();
            p30.takePending();
            if (p30.shouldRenderTimestamp(t0 + i * 33333333L)) r30++;
        }
        check(r30 == 60 && p30.pacedSkips() == 0L, "30Hz progressive -> 60 renders, 0 skips");

        // 3) Jittered 59.94Hz (+-6ms alternating) stays locked at 60 renders, 0 parityResyncs
        FramePacer pj = new FramePacer();
        int rj = 0;
        for (int i = 0; i < 120; i++) {
            long jitter = (i % 2 == 0) ? 6000000L : -6000000L;
            pj.markArrival();
            pj.takePending();
            if (pj.shouldRenderTimestamp(t0 + i * step59 + jitter)) rj++;
        }
        check(rj == 60 && pj.parityResyncs() == 0L, "Jittered 59.94Hz locked at 60 renders, 0 parityResyncs, got rj=" + rj);

        // 4) Stall recovery, tsNs == 0 fallback, and markArrival/takePending handoff
        FramePacer ps = new FramePacer();
        check(ps.shouldRenderTimestamp(t0), "initial frame renders");
        check(!ps.shouldRenderTimestamp(t0 + 16683333L), "16.7ms odd field skipped");
        check(ps.shouldRenderTimestamp(t0 + 120000000L), "stall >45ms resyncs and renders");
        check(ps.shouldRenderTimestamp(0L), "tsNs==0 fallback renders");
        check(ps.markArrival() == 0 && ps.markArrival() == 1 && ps.pendingCount() == 2, "markArrival increments pending");
        check(ps.takePending() == 2 && ps.pendingCount() == 0, "takePending drains pending to 0");
        ps.reset();
        check(ps.pendingCount() == 0 && ps.shouldRenderTimestamp(t0), "reset restarts phase cleanly");

        // 5) CanSignals.snapshotInto & zero-alloc FN_PAS11 all-zero
        CanSignals sig = new CanSignals();
        byte[] pasZero = new byte[] { 0x00, 0x00, 0x00, 0x00 };
        byte[] whl = new byte[] { 0x20, 0x00, 0x20, 0x00, 0x20, 0x00, 0x20, 0x00 };
        sig.onRecord(CanSignals.FN_PAS11, pasZero, 0, pasZero.length, 10L);
        sig.onRecord(CanSignals.FN_WHL_SPD11, whl, 0, whl.length, 20L);
        CanSignals.Snapshot sCopy = sig.snapshot();
        CanSignals.Snapshot sInto = new CanSignals.Snapshot();
        sig.snapshotInto(sInto);
        check("00000000".equals(sInto.pas11Hex), "all-zero PAS11 returns canonical 00000000");
        check(sInto.pas11Hex == sCopy.pas11Hex, "all-zero PAS11 reuses canonical interned string");
        checkClose(sInto.whlRl, sCopy.whlRl, 1e-6, "snapshotInto matches snapshot whlRl");

        // 6) Wall-clock anti-double-drop recovery after GL stall
        FramePacer pw = new FramePacer();
        long wall0 = 500000000000L;
        check(pw.shouldRenderTimestamp(t0, wall0), "wall-clock initial frame renders");
        check(!pw.shouldRenderTimestamp(t0 + step59, wall0 + step59), "normal 16.7ms odd field skipped");
        check(pw.shouldRenderTimestamp(t0 + 2 * step59, wall0 + 2 * step59), "normal 33.4ms even field renders");
        // Simulate a 40ms GL stall followed by a delayed odd field (+step59 after last rendered ts)
        check(pw.shouldRenderTimestamp(t0 + 3 * step59, wall0 + 2 * step59 + 40000000L),
                "wall stall >=38ms recovers on odd field instead of double-dropping");
        check(pw.parityResyncs() == 1L, "wall stall recovery increments parityResyncs: " + pw.parityResyncs());
        check(!pw.shouldRenderTimestamp(t0 + 4 * step59, wall0 + 2 * step59 + 40000000L + step59),
                "re-anchored pacer resumes skipping next odd field");

        // 7) Zero-alloc ProbeSession.formatTelemetryCsvRow exact parity with String.format
        CanSignals.Snapshot cs = new CanSignals.Snapshot();
        cs.gear = 7;
        cs.whlFl = 1.0312;
        cs.whlFr = 0.005;
        cs.whlRl = 2.500;
        cs.whlRr = 12.3456;
        cs.sasDeg = -415.04;
        cs.sasSpd = 12;
        cs.evSpeedKph = 1.25;
        cs.brakeBar = 18.4;
        cs.pas11Hex = "00000000";
        StringBuilder csvSb = new StringBuilder(160);
        ProbeSession.formatTelemetryCsvRow(csvSb, 1234L, 0x09, cs, 1);
        String expectedCsv = String.format(Locale.US,
                "1234,0x09,7,1.031,0.005,2.500,12.346,-415.0,12,1.3,18.4,00000000,1,\n");
        check(expectedCsv.equals(csvSb.toString()),
                "zero-alloc CSV row exact parity: got=" + csvSb + " exp=" + expectedCsv);

        cs.whlFl = Double.NaN;
        cs.whlFr = Double.NaN;
        cs.sasDeg = -0.02;
        cs.evSpeedKph = 0.0;
        cs.brakeBar = Double.NaN;
        csvSb.setLength(0);
        ProbeSession.formatTelemetryCsvRow(csvSb, 5678L, 0x2F, cs, -1);
        String expectedNanCsv = "5678,0x2F,7,,,2.500,12.346,0.0,12,0.0,,00000000,-1,\n";
        check(expectedNanCsv.equals(csvSb.toString()),
                "zero-alloc CSV NaN/sign handling: got=" + csvSb);

        System.out.println("HostTests: FramePacer + CanSignals zero-alloc OK");
    }

    private static void testPerfMetricsEarlyOpenAndPacerReuse() {
        // 1) P3 early open + open() bypass: cam0 starts and receives firstAvail BEFORE rcStartIn/rcStartOut
        PerfMetrics pm = new PerfMetrics();
        pm.applyEntryMarks(1000L, 1200L, 1200L, -1L, -1L);
        pm.markCam0OpenOk(1280L);
        pm.markCam0StartOk(1350L, 20, false);
        pm.markFirstAvail(1385L, false);
        pm.applyEntryMarks(-1L, -1L, -1L, 1650L, 1660L);
        pm.onRenderFrameStart(1665L, 1665000000L);
        pm.onDrawFrameEnd(3500L, true);

        String rep = pm.reportSection(3000L);
        check(rep.contains("gearR=0 rcOpenIn=200 rcOpenOut=200 rcStartIn=650 rcStartOut=660 cam0OpenOk=280 cam0StartOk=350 firstAvail=385 firstRender=665"),
                "P3 early-open timeline report: " + rep);
        String sum = pm.oneLineBootSummary("vav_live_gl", 720, 480, 20, 3000L);
        check(sum.contains("rToOpen=200 rToRend=665 openToRend=465 a1Ok=true retry=false"),
                "P3 early-open summary: " + sum);

        // 2) FramePacer.reset() clears counters across reused sessions and re-locks cleanly on session #2
        FramePacer p = new FramePacer();
        long t0 = 200000000000L;
        long step59 = 16683333L;
        for (int i = 0; i < 60; i++) {
            p.markArrival();
            p.takePending();
            p.shouldRenderTimestamp(t0 + i * step59);
        }
        check(p.drainedFrames() == 60L && p.pacedSkips() == 30L, "session 1 drained=60 skips=30");

        p.reset();
        check(p.drainedFrames() == 0L && p.pacedSkips() == 0L && p.parityResyncs() == 0L && p.pendingCount() == 0,
                "reset clears all FramePacer session counters");

        long t1 = 300000000000L;
        int s2Renders = 0;
        for (int i = 0; i < 60; i++) {
            p.markArrival();
            p.takePending();
            if (p.shouldRenderTimestamp(t1 + i * step59)) s2Renders++;
        }
        check(s2Renders == 30 && p.drainedFrames() == 60L && p.pacedSkips() == 30L && p.parityResyncs() == 0L,
                "session 2 locks cleanly to 30fps after reset, renders=" + s2Renders);

        // 3) anchorTimestamp keeps drained/skips counts while anchoring visible start phase
        FramePacer pa = new FramePacer();
        pa.recordDrainOnly();
        pa.recordDrainOnly();
        pa.anchorTimestamp(t1);
        check(pa.drainedFrames() == 2L, "pre-window drains counted");
        check(!pa.shouldRenderTimestamp(t1 + step59), "first odd field after visible anchor is skipped");
        check(pa.shouldRenderTimestamp(t1 + 2 * step59), "next even field after visible anchor renders");

        // 4) gear_r_preopen timeline: firstRender occurs BEFORE rcOpenIn/rcStartIn
        PerfMetrics pPre = new PerfMetrics();
        pPre.applyEntryMarks(1000L, -1L, -1L, -1L, -1L);
        pPre.markCam0OpenOk(1180L);
        pPre.markCam0StartOk(1350L, 20, false);
        pPre.markFirstAvail(1385L, false);
        pPre.onRenderFrameStart(1420L, 1420000000L);
        pPre.onDrawFrameEnd(3200L, true);
        pPre.applyEntryMarks(-1L, 1620L, 1620L, 2120L, 2125L);

        String repPre = pPre.reportSection(3000L);
        check(repPre.contains("gearR=0 rcOpenIn=620 rcOpenOut=620 rcStartIn=1120 rcStartOut=1125 cam0OpenOk=180 cam0StartOk=350 firstAvail=385 firstRender=420"),
                "gear_r_preopen timeline report: " + repPre);
        String sumPre = pPre.oneLineBootSummary("vav_live_gl", 720, 480, 20, 3000L);
        check(sumPre.contains("rToOpen=620 rToRend=420 openToRend=-200 a1Ok=true retry=false"),
                "gear_r_preopen summary: " + sumPre);
        System.out.println("HostTests: PerfMetrics P3 early-open + FramePacer reuse OK");
    }

    private static void testRecordingPolicyAndRetention() throws Exception {
        // 1) nextClipBaseName format and uniqueness on identical epochMs
        long ts = 1796045843123L;
        String n1 = RecordingPolicy.nextClipBaseName(ts);
        String n2 = RecordingPolicy.nextClipBaseName(ts);
        check(n1.matches("^vav_\\d{8}_\\d{6}_\\d{3}_\\d{2}$") && n1.length() == 26, "clip name format: " + n1);
        check(!n1.equals(n2), "rapid clip names are unique on identical ms: " + n1 + " vs " + n2);

        // 2) Monotonic PTS clamping (ns and us)
        check(RecordingPolicy.clampMonotonicNs(-5L, -1L) == 0L, "initial negative ns clamped to 0");
        check(RecordingPolicy.clampMonotonicNs(50_000_000L, -1L) == 50_000_000L, "initial positive ns preserved");
        check(RecordingPolicy.clampMonotonicNs(120_000_000L, 50_000_000L) == 120_000_000L, "advancing ns preserved");
        check(RecordingPolicy.clampMonotonicNs(120_000_000L, 120_000_000L) == 121_000_000L, "equal ns bumps +1ms");
        check(RecordingPolicy.clampMonotonicNs(90_000_000L, 120_000_000L) == 121_000_000L, "backward ns bumps +1ms");

        check(RecordingPolicy.clampMonotonicUs(-5L, -1L) == 0L, "initial negative us clamped to 0");
        check(RecordingPolicy.clampMonotonicUs(66_000L, 66_000L) == 67_000L, "equal us bumps +1ms");
        check(RecordingPolicy.clampMonotonicUs(40_000L, 66_000L) == 67_000L, "backward us bumps +1ms");

        // 3) Keep-clip boundaries
        check(!RecordingPolicy.shouldKeepClip(4, 32768L), "rejects <5 frames");
        check(!RecordingPolicy.shouldKeepClip(5, 16383L), "rejects <16KB");
        check(RecordingPolicy.shouldKeepClip(5, 16384L), "keeps >=5 frames and >=16KB");

        // 4) Dual-resolution layout & FOV crop invariants
        check(RecordingPolicy.computeScaledVavWidth(1780, 720) == 640, "1780x720 vavW=640");
        check(RecordingPolicy.computeScaledVavWidth(1920, 720) == 640, "1920x720 vavW=640");
        int vav640 = RecordingPolicy.computeScaledVavWidth(640, 256);
        int vav480 = RecordingPolicy.computeScaledVavWidth(480, 192);
        check(vav640 == 228, "640x256 scaled vavW=" + vav640);
        check(vav480 == 171, "480x192 scaled vavW=" + vav480);
        checkClose(RecordingPolicy.computeLiveCropSpan(640 - vav640, 256),
                RecordingPolicy.computeLiveCropSpan(1780 - 640, 720),
                0.025, "640x256 live FOV crop matches 1780x720");
        checkClose(RecordingPolicy.computeLiveCropSpan(480 - vav480, 192),
                RecordingPolicy.computeLiveCropSpan(1780 - 640, 720),
                0.025, "480x192 live FOV crop matches 1780x720");

        // 4a) KitKat SoftAVCEncoder AVC_LEVEL2 (396 MBs) guard & profile ladder
        check(RecordingPolicy.macroblockCount(640, 256) == 640, "640x256 is 640 macroblocks");
        check(!RecordingPolicy.fitsSoftwareAvcLevel2(640, 256), "640x256 exceeds KitKat 396 MB limit");
        check(RecordingPolicy.macroblockCount(512, 192) == 384, "512x192 is 384 macroblocks");
        check(RecordingPolicy.fitsSoftwareAvcLevel2(512, 192), "512x192 fits KitKat 396 MB limit");
        check(RecordingPolicy.fitsSoftwareAvcLevel2(480, 192), "480x192 (360 MBs) fits KitKat limit");
        check(RecordingPolicy.fitsSoftwareAvcLevel2(352, 144), "352x144 (198 MBs) fits KitKat limit");
        check(RecordingPolicy.fitsSoftwareAvcLevel2(320, 128), "320x128 (160 MBs) fits KitKat limit");
        check(!RecordingPolicy.fitsSoftwareAvcLevel2(500, 192), "non-multiple-of-16 width rejected");

        int[][] swProfiles = RecordingPolicy.encoderProfiles(true);
        check(swProfiles.length >= 4, "SW encoder profile ladder has >= 4 tiers");
        for (int i = 0; i < swProfiles.length; i++) {
            int pw = swProfiles[i][0];
            int ph = swProfiles[i][1];
            int pbr = swProfiles[i][2];
            check(RecordingPolicy.fitsSoftwareAvcLevel2(pw, ph), "SW profile fits AVC_LEVEL2: " + pw + "x" + ph);
            check(pbr > 0 && pbr <= 2_000_000, "SW profile bitrate within Level 2 cap: " + pbr);
            int pVavW = RecordingPolicy.computeScaledVavWidth(pw, ph);
            check(pVavW > 0 && pVavW < pw, "SW profile vavW in bounds: " + pVavW + " < " + pw);
            float cropSpan = RecordingPolicy.computeLiveCropSpan(pw - pVavW, ph);
            check(cropSpan > 0f && cropSpan <= 1.0f, "SW profile live crop span valid: " + cropSpan);
        }
        int[][] hwProfiles = RecordingPolicy.encoderProfiles(false);
        check(hwProfiles.length >= 3
                && hwProfiles[0][0] == RecordingPolicy.DEFAULT_WIDTH
                && hwProfiles[0][1] == RecordingPolicy.DEFAULT_HEIGHT
                && hwProfiles[0][2] == RecordingPolicy.DEFAULT_BITRATE,
                "HW profile ladder starts at 640x256");

        // 4b) RGBA bottom-up to BT.601 YUV420 (I420 planar & NV12 semi-planar)
        byte[] rgba4x4 = new byte[4 * 4 * 4];
        int[][] rowCols = new int[][] {
                { 0, 0, 0 },       // bottom GL row 0 -> top-down y=3 (black)
                { 0, 255, 0 },     // GL row 1 -> top-down y=2 (green)
                { 255, 0, 0 },     // GL row 2 -> top-down y=1 (red)
                { 255, 255, 255 }  // top GL row 3 -> top-down y=0 (white)
        };
        for (int r = 0; r < 4; r++) {
            for (int c = 0; c < 4; c++) {
                int p = (r * 4 + c) * 4;
                rgba4x4[p] = (byte) rowCols[r][0];
                rgba4x4[p + 1] = (byte) rowCols[r][1];
                rgba4x4[p + 2] = (byte) rowCols[r][2];
                rgba4x4[p + 3] = (byte) 255;
            }
        }
        byte[] i420 = new byte[4 * 4 * 3 / 2];
        RecordingPolicy.rgbaBottomUpToYuv420(rgba4x4, 4, 4, i420, false);
        check((i420[0] & 0xFF) == 235, "I420 top row is flipped GL top (white Y=235)");
        check((i420[12] & 0xFF) == 16, "I420 bottom row is flipped GL bottom (black Y=16)");
        check((i420[16] & 0xFF) == 128 && (i420[20] & 0xFF) == 128, "I420 white U=128 V=128");

        byte[] nv12 = new byte[4 * 4 * 3 / 2];
        RecordingPolicy.rgbaBottomUpToYuv420(rgba4x4, 4, 4, nv12, true);
        check((nv12[0] & 0xFF) == 235 && (nv12[12] & 0xFF) == 16, "NV12 vertical flip matches I420");
        check((nv12[16] & 0xFF) == 128 && (nv12[17] & 0xFF) == 128, "NV12 interleaved white U=128 V=128");

        // Solid 2x2 red chroma test (BT.601: U<100, V>200)
        byte[] rgbaRed = new byte[2 * 2 * 4];
        for (int i = 0; i < 4; i++) {
            rgbaRed[i * 4] = (byte) 255;
            rgbaRed[i * 4 + 3] = (byte) 255;
        }
        byte[] redI420 = new byte[6];
        byte[] redNv12 = new byte[6];
        RecordingPolicy.rgbaBottomUpToYuv420(rgbaRed, 2, 2, redI420, false);
        RecordingPolicy.rgbaBottomUpToYuv420(rgbaRed, 2, 2, redNv12, true);
        check((redI420[4] & 0xFF) < 100 && (redI420[5] & 0xFF) > 200,
                "I420 red chroma U=" + (redI420[4] & 0xFF) + " V=" + (redI420[5] & 0xFF));
        check((redNv12[4] & 0xFF) < 100 && (redNv12[5] & 0xFF) > 200,
                "NV12 red chroma U=" + (redNv12[4] & 0xFF) + " V=" + (redNv12[5] & 0xFF));

        // 5) enforceLocalRetention: stale .part + fresh .part + byte & file count pruning
        File tmpDir = new File(System.getProperty("java.io.tmpdir"), "vav_rec_test_" + System.nanoTime());
        check(tmpDir.mkdirs(), "create temp dir for retention test");
        try {
            long now = 2_000_000_000L;
            File stalePart = writeDummyFile(tmpDir, "vav_old.mp4.part", 500, now - 700_000L);
            File freshPart = writeDummyFile(tmpDir, "vav_cur.mp4.part", 500, now - 10_000L);
            File mp4_1 = writeDummyFile(tmpDir, "vav_01.mp4", 4000, now - 50_000L);
            File mp4_2 = writeDummyFile(tmpDir, "vav_02.mp4", 4000, now - 40_000L);
            File mp4_3 = writeDummyFile(tmpDir, "vav_03.mp4", 4000, now - 30_000L);
            File mp4_4 = writeDummyFile(tmpDir, "vav_04.mp4", 4000, now - 20_000L);

            RecordingPolicy.enforceLocalRetention(tmpDir, 9000L, 3, 600_000L, now);
            check(!stalePart.exists(), "stale .part deleted");
            check(freshPart.exists(), "fresh .part preserved");
            check(!mp4_1.exists() && !mp4_2.exists(), "oldest mp4s pruned to respect byte cap");
            check(mp4_3.exists() && mp4_4.exists(), "newest mp4s preserved under byte cap");

            // Also verify count cap when bytes are within budget
            File mp4_5 = writeDummyFile(tmpDir, "vav_05.mp4", 1000, now - 10_000L);
            File mp4_6 = writeDummyFile(tmpDir, "vav_06.mp4", 1000, now - 5_000L);
            RecordingPolicy.enforceLocalRetention(tmpDir, 100_000L, 2, 600_000L, now);
            check(!mp4_3.exists() && !mp4_4.exists(), "oldest pruned to satisfy maxFiles=2");
            check(mp4_5.exists() && mp4_6.exists(), "newest 2 preserved when maxFiles=2");
        } finally {
            File[] rem = tmpDir.listFiles();
            if (rem != null) {
                for (int i = 0; i < rem.length; i++) rem[i].delete();
            }
            tmpDir.delete();
        }

        // 6) Recording status badge & banner formatting helpers
        check("00:00".equals(RecordingPolicy.formatDurationMmSs(-500L)), "negative elapsed clamps to 00:00");
        check("01:23".equals(RecordingPolicy.formatDurationMmSs(83_500L)), "83.5s formats as 01:23");
        check("10:00".equals(RecordingPolicy.formatDurationMmSs(600_000L)), "600s formats as 10:00");
        check("568KB".equals(RecordingPolicy.formatSizeMb(568L * 1024L)), "sub-1MB formats in KB");
        check("1.8MB".equals(RecordingPolicy.formatSizeMb(1_887_437L)), ">=1MB formats in MB");

        check("녹화중 01:23".equals(RecordingPolicy.formatBadgeText(RecordingPolicy.REC_STATE_RECORDING, 83_000L)), "badge recording");
        check("녹화 종료 · 저장중...".equals(RecordingPolicy.formatBadgeText(RecordingPolicy.REC_STATE_SAVING, 0L)), "badge saving");
        check("내부 저장 · USB 복사중".equals(RecordingPolicy.formatBadgeText(RecordingPolicy.REC_STATE_SAVED, 0L)), "badge saved internal");
        check("USB 저장 완료".equals(RecordingPolicy.formatBadgeText(RecordingPolicy.REC_STATE_USB_SAVED, 0L)), "badge usb saved");
        check("녹화 종료 (미저장)".equals(RecordingPolicy.formatBadgeText(RecordingPolicy.REC_STATE_DISCARDED, 0L)), "badge discarded");
        check("녹화 저장 실패".equals(RecordingPolicy.formatBadgeText(RecordingPolicy.REC_STATE_FAILED, 0L)), "badge failed");
        check("".equals(RecordingPolicy.formatBadgeText(RecordingPolicy.REC_STATE_IDLE, 0L)), "badge idle");

        check("녹화 시작".equals(RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_RECORDING, 0L, 0L, false)), "banner recording");
        check("녹화 종료 · 저장중...".equals(RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_SAVING, 0L, 0L, false)), "banner saving");
        check("내부 저장 완료 (1.8MB · 29초) · USB 복사중...".equals(RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_SAVED, 1_887_437L, 29_400L, false)), "banner internal saved full");
        check("내부 부분 저장 (568KB) · USB 복사중...".equals(RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_SAVED, 568L * 1024L, 0L, true)), "banner internal saved partial bytes-only");
        check("내부 저장 완료 · USB 복사중...".equals(RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_SAVED, 0L, 0L, false)), "banner internal saved no-meta");
        check("USB 저장 완료 · 분리 가능 (1.8MB · 29초)".equals(RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_USB_SAVED, 1_887_437L, 29_400L, false)), "banner usb saved full");
        check("USB 부분 저장 완료 · 분리 가능 (568KB)".equals(RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_USB_SAVED, 568L * 1024L, 0L, true)), "banner usb saved partial bytes-only");
        check("USB 저장 완료 · 분리 가능".equals(RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_USB_SAVED, 0L, 0L, false)), "banner usb saved no-meta");
        check("내부 저장 완료 (1.8MB · 29초) · USB 미연결".equals(RecordingPolicy.formatInternalOnlyBannerText(1_887_437L, 29_400L, false)), "banner internal only full");
        check("내부 부분 저장 (568KB) · USB 미연결".equals(RecordingPolicy.formatInternalOnlyBannerText(568L * 1024L, 0L, true)), "banner internal only partial");
        check("내부 저장 유지 · USB 연결 시 자동 복사".equals(RecordingPolicy.formatUsbPendingTimeoutBannerText()), "banner usb pending timeout");
        check("녹화 종료 (짧은 구간 미저장)".equals(RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_DISCARDED, 0L, 0L, false)), "banner discarded");
        check("녹화 종료 · 저장 실패".equals(RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_FAILED, 0L, 0L, false)), "banner failed");
        check("".equals(RecordingPolicy.formatBannerText(RecordingPolicy.REC_STATE_IDLE, 0L, 0L, false)), "banner idle");

        check(RecordingPolicy.isClipListedInSyncMarker("vav_a.mp4", "vav_a.mp4"), "sync marker exact match");
        check(RecordingPolicy.isClipListedInSyncMarker("vav_a.mp4 vav_b.mp4\n", "vav_b.mp4"), "sync marker multi-file match");
        check(!RecordingPolicy.isClipListedInSyncMarker("vav_a.mp4.part", "vav_a.mp4"), "sync marker rejects prefix mismatch");
        check(!RecordingPolicy.isClipListedInSyncMarker("", "vav_a.mp4"), "sync marker empty");
        check(!RecordingPolicy.isClipListedInSyncMarker(null, "vav_a.mp4"), "sync marker null marker");
        check(!RecordingPolicy.isClipListedInSyncMarker("vav_a.mp4", null), "sync marker null target");
        check(RecordingPolicy.isUsbMarkedAbsent("none\n"), "usb absent none");
        check(!RecordingPolicy.isUsbMarkedAbsent("ready\n"), "usb ready not absent");
        check(!RecordingPolicy.isUsbMarkedAbsent(""), "usb state empty not absent");
        check(!RecordingPolicy.isUsbMarkedAbsent(null), "usb state null not absent");

        System.out.println("HostTests: RecordingPolicy + retention OK");
    }

    private static File writeDummyFile(File dir, String name, int bytes, long mtime) throws Exception {
        File f = new File(dir, name);
        java.io.FileOutputStream fos = new java.io.FileOutputStream(f);
        try {
            fos.write(new byte[bytes]);
        } finally {
            fos.close();
        }
        f.setLastModified(mtime);
        return f;
    }

    private static void testDashboardModelParity() throws Exception {
        List<DashboardModel.SettingSpec> specs = DashboardModel.ALL_SPECS;
        check(specs.size() == 27, "DashboardModel exposes all 27 settings: " + specs.size());

        Map<String, Object> defs = DashboardModel.defaultsMap();
        check(defs.size() == 27, "defaultsMap size == 27");

        File settingsFile = new File("vav-probe", "settings.json");
        check(settingsFile.isFile(), "vav-probe/settings.json exists on host");
        byte[] raw = new byte[(int) settingsFile.length()];
        FileInputStream fis = new FileInputStream(settingsFile);
        try {
            int off = 0;
            while (off < raw.length) {
                int r = fis.read(raw, off, raw.length - off);
                if (r < 0) break;
                off += r;
            }
        } finally {
            fis.close();
        }
        String jsonText = new String(raw, "UTF-8");

        Set<String> modelKeys = new HashSet<String>();
        for (int i = 0; i < specs.size(); i++) {
            DashboardModel.SettingSpec sp = specs.get(i);
            check(modelKeys.add(sp.key), "unique setting key: " + sp.key);
            check(defs.containsKey(sp.key), "defaultsMap contains key: " + sp.key);
            if (sp.kind == DashboardModel.KIND_TOGGLE) {
                check(defs.get(sp.key) instanceof Boolean, "toggle default is Boolean for " + sp.key);
                check(((Boolean) defs.get(sp.key)).booleanValue() == sp.defaultBool, "toggle default matches " + sp.key);
            } else {
                check(defs.get(sp.key) instanceof String, "choice default is String for " + sp.key);
                check(sp.options != null && sp.options.length >= 2, "choice has options: " + sp.key);
                check(DashboardModel.indexOfOption(sp, sp.defaultStr) >= 0, "defaultStr is valid option: " + sp.key);
                for (int oi = 0; oi < sp.options.length; oi++) {
                    check(jsonText.contains("\"value\": \"" + sp.options[oi].value + "\""),
                            "settings.json contains option " + sp.options[oi].value + " for " + sp.key);
                }
            }
            check(jsonText.contains("\"key\": \"" + sp.key + "\""), "settings.json contains key " + sp.key);
        }

        // Verify stepper bounds clamping and stepping
        DashboardModel.SettingSpec sr = DashboardModel.findByKey("steer_ratio");
        check(sr != null, "find steer_ratio");
        check("12.5".equals(DashboardModel.stepChoice(sr, "auto", 1)), "steer_ratio step +1");
        check("auto".equals(DashboardModel.stepChoice(sr, "auto", -1)), "steer_ratio clamp at min");
        check("14.5".equals(DashboardModel.stepChoice(sr, "14.5", 1)), "steer_ratio clamp at max");
        check(DashboardModel.displayLabel(sr, "unknown").equals("unknown"), "unknown falls back cleanly");

        DashboardModel.SettingSpec yaw = DashboardModel.findByKey("yaw_offset_deg");
        check(yaw != null && "-2.0".equals(yaw.defaultStr), "yaw_offset_deg defaults to -2.0");
        check(DashboardModel.indexOfOption(yaw, "-2.5") >= 0, "yaw_offset_deg includes -2.5 step");

        DashboardModel.SettingSpec pitch = DashboardModel.findByKey("pitch_offset_deg");
        check(pitch != null && "+2.0".equals(pitch.defaultStr), "pitch_offset_deg defaults to +2.0");
        check("+2.5".equals(DashboardModel.stepChoice(pitch, "+2.0", 1)), "pitch_offset_deg step +1");
        check("-2.0".equals(DashboardModel.stepChoice(pitch, "-2.0", -1)), "pitch_offset_deg clamp min");
        check("+3.0".equals(DashboardModel.stepChoice(pitch, "+3.0", 1)), "pitch_offset_deg clamp max");

        DashboardModel.SettingSpec pSz = DashboardModel.findByKey("preview_size");
        check(pSz != null && "default".equals(pSz.defaultStr), "preview_size defaults to default");

        DashboardModel.SettingSpec cpm = DashboardModel.findByKey("can_profile_mode");
        check(cpm != null && "auto".equals(cpm.defaultStr) && cpm.options.length == 4,
                "can_profile_mode defaults to auto with 4 options");
        DashboardModel.SettingSpec clm = DashboardModel.findByKey("can_learn_mode");
        check(clm != null && !clm.defaultBool, "can_learn_mode defaults to false");
        DashboardModel.SettingSpec cpr = DashboardModel.findByKey("can_profile_reset");
        check(cpr != null && !cpr.defaultBool, "can_profile_reset defaults to false");

        String cpSum = DashboardModel.parseCanProfileSummary(
                "{\"v\":1,\"source\":\"learned\",\"profile_id\":\"learned\",\"fn_whl\":119,\"fn_sas\":68,\"fn_gear\":51,\"sas_sign\":-1}");
        check(cpSum.contains("학습됨") && cpSum.contains("0x77") && cpSum.contains("0x44")
                && cpSum.contains("0x33") && cpSum.contains("반전"),
                "parseCanProfileSummary learned: " + cpSum);
        String cpAutoLearned = DashboardModel.parseCanProfileSummary(
                "{\"v\":1,\"source\":\"auto\",\"profile_id\":\"learned\",\"fn_whl\":110,\"fn_sas\":83,\"fn_gear\":94,\"sas_sign\":1}");
        check(cpAutoLearned.contains("학습됨") && !cpAutoLearned.contains("자동감지"),
                "parseCanProfileSummary auto+learned shows 학습됨: " + cpAutoLearned);
        String cpAuto = DashboardModel.parseCanProfileSummary(
                "{\"v\":1,\"source\":\"auto\",\"profile_id\":\"ikpe2\",\"fn_whl\":110,\"fn_sas\":83,\"fn_gear\":94,\"sas_sign\":1}");
        check(cpAuto.contains("자동감지") && cpAuto.contains("ikpe2") && cpAuto.contains("0x6E"),
                "parseCanProfileSummary auto: " + cpAuto);

        DashboardModel.LearnStatus ls = DashboardModel.parseCanLearnStatus(
                "state=RUNNING\nstep=3\nprogress=3/10\nmessage=기어를 N으로\ngear=pending\nsas=pending\nwhl=pending\n");
        check("RUNNING".equals(ls.state) && ls.step == 3 && "3/10".equals(ls.progress)
                && ls.message.contains("N"), "parseCanLearnStatus");

        check(DashboardModel.findByKey("hide_pgs_test") == null, "hide_pgs_test removed");

        // Verify auto_cal parser (v=2)
        String parsed = DashboardModel.parseAutoCalSummary(
                "v=2\nsteer_ratio=13.2860\nratio_samples=87\nsas_offset_deg=-0.7200\noffset_samples=2979\n");
        check(parsed.contains("13.29") && parsed.contains("87") && parsed.contains("-0.72"),
                "parseAutoCalSummary: " + parsed);
        check(DashboardModel.parseAutoCalSummary(null).contains("없음"), "null auto_cal summary");
        System.out.println("HostTests: DashboardModel parity (27/27 settings) OK");
    }

    private static void testCn7Compatibility() {
        VehicleProfile car = VehicleProfile.forDevice("CN7.KOR.0000.V039.001.260902", "tcc897x");
        check(car == VehicleProfile.CN7 && car.wheelbaseM == 2.720, "CN7 product profile");
        check(VehicleProfile.forDevice("CN7HEV.OTHER", "tcc897x") != car, "avoid product prefix collision");
        check(car.matchesCanMap(VehicleProfile.IKPE2) && !car.sameGeometryAs(VehicleProfile.IKPE2),
                "shared CAN, separate geometry");
        String json = "{\"profile_id\":\"cn7\",\"fx\":489}";
        check(CalibrationOverride.parseAndApply(car, json).fx == 489f, "CN7 optics accepted");
        check(CalibrationOverride.parseAndApply(VehicleProfile.IKPE2, json) == VehicleProfile.IKPE2,
                "CN7 calibration must not leak to G70");
        CanProfileStore.StoredCanProfile stale = new CanProfileStore.StoredCanProfile(
                "learned", "learned", 110, 83, 94, 6, 5, 0, 0, 7, 6, 5, 1, 10);
        check(stale.resolve(car) == car, "ignore conflicting learned gear position on CN7");
        check(stale.resolve(VehicleProfile.NIRO_EV).isLearned, "unknown cars can still learn");
        check(CanProfileStore.StoredCanProfile.fromProfile(VehicleProfile.IKPE2, "auto", 1).resolve(car) == car,
                "migrate saved IKPE2 on CN7");
        CanSignals sig = new CanSignals(car, false);
        int[] selector = {0x87, 0x86, 0x85, 0x86, 0x87, 0x80, 0x8e};
        int[] expected = {7, 6, 5, 6, 7, 0, 14};
        for (int i = 0; i < selector.length; i++) {
            byte[] raw = {0, (byte) selector[i], 8, -1, 58, (byte) (i * 31), 0, 4};
            sig.onRecord(94, raw, 0, raw.length, i * 87L);
            check(sig.snapshot().gear == expected[i] && sig.snapshot().rawGearByte == selector[i], "CN7 selector " + i);
        }
        StringBuilder row = new StringBuilder();
        ProbeSession.formatTelemetryCsvRow(row, 100, 94, sig.snapshot(), 0);
        check(row.toString().endsWith(",0,0x8E\n"), "full raw byte in CSV");
        check(car.matchesCanMap(runCanLearnerScenario(94, 1, 0, 0, 7, 6, 5, 83, 1, 110, car)),
                "CN7 learner ignores rear UI active in N/D");

        Cn7PreviewPolicy guard = new Cn7PreviewPolicy();
        CanSignals.Snapshot s = new CanSignals.Snapshot();
        s.whlFl = s.whlFr = s.whlRl = s.whlRr = 10.25;
        for (int gear : new int[]{7, 6, 14, 0}) {
            s.gear = gear;
            guard.gear(gear, 1, 50);
            check(!guard.wheels(s, 50) && !guard.wheels(s, 60), "never exit gear " + gear);
        }
        s.gear = 5;
        guard.gear(5, 1, 100);
        check(!guard.wheels(s, 100) && !guard.wheels(s, 100), "no duplicate speed samples");
        s.whlFl = Double.NaN;
        check(!guard.wheels(s, 155), "invalid front resets confirmation");
        s.whlFl = 10.25;
        guard.gear(5, 1, 200);
        check(!guard.wheels(s, 200) && guard.wheels(s, 290), "two valid D samples");
        check(!guard.canExit(5, 1, 300) && !guard.canExit(5, -1, 300), "OEM active or unknown");
        check(!guard.canExit(7, 0, 300) && !guard.canExit(5, 0, 700), "R and stale blocked");
        check(guard.canExit(5, 0, 300), "OEM off with fresh forward motion");
        guard.gear(7, 0, 305);
        check(!guard.canExit(5, 0, 310), "cancel queued exit on R");
        guard.gear(5, 1, 420);
        s.whlFl = s.whlFr = s.whlRl = s.whlRr = 9.99;
        check(!guard.wheels(s, 420) && !guard.wheels(s, 490), "no exit below threshold");
        RecordingPolicy.PreviewPacing pace = new RecordingPolicy.PreviewPacing();
        long nominal = RecordingPolicy.MIN_FRAME_INTERVAL_NS;
        check(pace.onRender(0) == nominal && pace.onRender(100000000) == nominal, "isolated delay");
        check(pace.onRender(200000000) == 2 * nominal, "reduce recorder after long intervals");
        for (long n = 233000000; n < 3300000000L; n += 33000000) pace.onRender(n);
        check(pace.onRender(3300000000L) == nominal, "recorder recovers after smooth preview");
        System.out.println("HostTests: CN7 profile, learning, exit and recording pacing OK");
    }

    private static void testV0522Regressions() throws Exception {
        String glSrc = readTextUtf8(new File("vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java"));
        check(!glSrc.contains("isRB("), "VavGlRenderer no longer uses broad isRB()");
        check(glSrc.contains("bool isBL(") && glSrc.contains("bool isRD(") && glSrc.contains("rSolid")
                && glSrc.contains("bool isNW("),
                "VavGlRenderer splits isBL/isRD with rSolid and neutral-white isNW guard");

        String hooksSrc = readTextUtf8(new File("vav-probe/src/dev/hkgvav/probe/RearCameraHooks.java"));
        check(hooksSrc.contains("if (!installed || mod == null)"),
                "RearCameraHooks.onConfigOrEnableChanged ignores non-installed processes");
        check(hooksSrc.contains("resetSavedCanProfile()"),
                "RearCameraHooks supports deleting auto_can_profile.json via can_profile_reset");
        check(!hooksSrc.contains("gear_r_preopen_overlay_attached"),
                "gear_r_preopen does not flash overlay before stock RearCamera.open()");

        String hsSrc = readTextUtf8(new File("vav-probe/src/dev/hkgvav/probe/HscanTelemetry.java"));
        check(hsSrc.contains("GEAR_R_DEBOUNCE_SAMPLES") && hsSrc.contains("watcherGearRStreak"),
                "HscanTelemetry debounces gear==7 transitions and resets on reconnect");

        String studioSrc = readTextUtf8(new File("tools/cal_studio.py"));
        check(!studioSrc.contains("isRB(") && studioSrc.contains("bool isNW("),
                "cal_studio.py has no leftover isRB() references and includes isNW()");
        System.out.println("HostTests: v0.5.22/v0.5.23 CN7/red-floor/white-edge/reset regressions OK");
    }

    private static String readTextUtf8(File f) throws Exception {
        byte[] raw = new byte[(int) f.length()];
        FileInputStream fis = new FileInputStream(f);
        try {
            int off = 0;
            while (off < raw.length) {
                int r = fis.read(raw, off, raw.length - off);
                if (r < 0) break;
                off += r;
            }
        } finally {
            fis.close();
        }
        return new String(raw, "UTF-8");
    }

    private static void testMultiProfileAutoDetectAndCanLearner() {
        // 1) CN7 real-bus dead-zero 0x29/0x46 + live rolling 0x6E/0x53/0x5E switches NIRO_EV -> IKPE2
        byte[] zero8 = new byte[8];
        byte[][] cn7Whl = new byte[][] {
                new byte[] { 0x00, (byte) 0xC0, 0x00, (byte) 0x80, 0x00, 0x40, 0x00, (byte) 0x80 },
                new byte[] { 0x00, (byte) 0xC0, 0x00, (byte) 0xC0, 0x00, 0x40, 0x00, (byte) 0x80 },
                new byte[] { 0x00, 0x00, 0x00, 0x40, 0x00, 0x40, 0x00, (byte) 0x80 },
                new byte[] { 0x00, 0x00, 0x00, (byte) 0x80, 0x00, 0x40, 0x00, (byte) 0x80 }
        };
        byte[][] cn7Sas = new byte[][] {
                new byte[] { 0x05, 0x00, 0x00, 0x07, 0x02, 0x0C },
                new byte[] { 0x05, 0x00, 0x00, 0x07, (byte) 0x9B, 0x12 },
                new byte[] { 0x05, 0x00, 0x00, 0x07, 0x64, (byte) 0xD6 },
                new byte[] { 0x05, 0x00, 0x00, 0x07, (byte) 0xEC, 0x18 }
        };
        byte[] cn7GearR = new byte[] { 0x00, (byte) 0x87, 0x00, (byte) 0xFF, 0x48, 0x00, 0x00, (byte) 0x90 };
        CanSignals cn7Sig = new CanSignals(VehicleProfile.NIRO_EV, true);
        for (int i = 0; i < CanSignals.DEAD_ZERO_THRESHOLD - 1; i++) {
            cn7Sig.onRecord(0x29, zero8, 0, 8, i * 85L);
            cn7Sig.onRecord(0x46, zero8, 0, 8, i * 85L + 1);
            cn7Sig.onRecord(0x6E, cn7Whl[i % cn7Whl.length], 0, 8, i * 85L + 2);
            cn7Sig.onRecord(0x53, cn7Sas[i % cn7Sas.length], 0, 6, i * 85L + 3);
            cn7Sig.onRecord(0x5E, cn7GearR, 0, 8, i * 85L + 4);
            check(cn7Sig.profile() == VehicleProfile.NIRO_EV, "CN7 waits until dead-zero threshold");
        }
        cn7Sig.onRecord(0x29, zero8, 0, 8, 900L);
        cn7Sig.onRecord(0x46, zero8, 0, 8, 901L);
        check(cn7Sig.profile() == VehicleProfile.IKPE2, "CN7 dead-zero switches NIRO_EV -> IKPE2");
        cn7Sig.onRecord(0x5E, cn7GearR, 0, 8, 910L);
        check(cn7Sig.snapshot().gear == 7, "CN7 decodes R=7 after auto-switch");

        // 2) Reverse recovery: IKPE2 -> NIRO_EV on live Niro bus with dead 0x6E/0x53
        CanSignals revSig = new CanSignals(VehicleProfile.IKPE2, true);
        for (int i = 0; i < CanSignals.DEAD_ZERO_THRESHOLD; i++) {
            revSig.onRecord(0x6E, zero8, 0, 8, i * 85L);
            revSig.onRecord(0x53, zero8, 0, 6, i * 85L + 1);
            revSig.onRecord(0x29, cn7Whl[i % cn7Whl.length], 0, 8, i * 85L + 2);
            revSig.onRecord(0x46, cn7Sas[i % cn7Sas.length], 0, 5, i * 85L + 3);
        }
        check(revSig.profile() == VehicleProfile.NIRO_EV, "Reverse auto-detect switches IKPE2 -> NIRO_EV");

        // 3) Static repeated candidate bytes (no rolling counter/change) must NOT trigger dead-zero switch
        CanSignals staticGuard = new CanSignals(VehicleProfile.NIRO_EV, true);
        for (int i = 0; i < 15; i++) {
            staticGuard.onRecord(0x29, zero8, 0, 8, i * 85L);
            staticGuard.onRecord(0x46, zero8, 0, 8, i * 85L + 1);
            staticGuard.onRecord(0x6E, cn7Whl[0], 0, 8, i * 85L + 2);
            staticGuard.onRecord(0x53, cn7Sas[0], 0, 6, i * 85L + 3);
        }
        check(staticGuard.profile() == VehicleProfile.NIRO_EV, "static non-changing candidate does not false-switch");

        // 4) Parked NIRO_EV with live alive-counter bytes stays locked on NIRO_EV
        CanSignals stayParked = new CanSignals(VehicleProfile.NIRO_EV, true);
        for (int i = 0; i < 15; i++) {
            stayParked.onRecord(0x29, cn7Whl[i % cn7Whl.length], 0, 8, i * 85L);
            stayParked.onRecord(0x46, cn7Sas[i % cn7Sas.length], 0, 5, i * 85L + 1);
            stayParked.onRecord(0x6E, cn7Whl[i % cn7Whl.length], 0, 8, i * 85L + 2);
            stayParked.onRecord(0x53, cn7Sas[i % cn7Sas.length], 0, 6, i * 85L + 3);
        }
        check(stayParked.profile() == VehicleProfile.NIRO_EV, "live parked NIRO_EV stays locked");

        // 5) Manual mode (autoDetect=false) ignores dead-zero bus
        CanSignals manualSig = new CanSignals(VehicleProfile.NIRO_EV, false);
        for (int i = 0; i < 15; i++) {
            manualSig.onRecord(0x29, zero8, 0, 8, i * 85L);
            manualSig.onRecord(0x46, zero8, 0, 8, i * 85L + 1);
            manualSig.onRecord(0x6E, cn7Whl[i % cn7Whl.length], 0, 8, i * 85L + 2);
            manualSig.onRecord(0x53, cn7Sas[i % cn7Sas.length], 0, 6, i * 85L + 3);
        }
        check(manualSig.profile() == VehicleProfile.NIRO_EV, "autoDetect=false locks profile");

        // 6) CanLearner full 10-step discovery on unknown 3rd car (custom gear codes/byte/shift + inverted SAS)
        VehicleProfile unk = runCanLearnerScenario(
                0x33, 2, 4, 1, 2, 3, 4,
                0x44, -1, 0x77, VehicleProfile.NIRO_EV);
        check(unk != null && unk.isLearned, "CanLearner completed unknown 3rd car");
        check(unk.fnGear == 0x33 && unk.gearByteIndex == 2 && unk.gearBitShift == 4,
                "CanLearner gear slot: fn=0x" + Integer.toHexString(unk.fnGear) + " b=" + unk.gearByteIndex + " sh=" + unk.gearBitShift);
        check(unk.gearValP == 1 && unk.gearValR == 2 && unk.gearValN == 3 && unk.gearValD == 4,
                "CanLearner gear values");
        check(unk.fnSas11 == 0x44 && unk.sasSign == -1,
                "CanLearner SAS fn/sign: fn=0x" + Integer.toHexString(unk.fnSas11) + " sign=" + unk.sasSign);
        check(unk.fnWhlSpd11 == 0x77, "CanLearner WHL fn=0x" + Integer.toHexString(unk.fnWhlSpd11));

        // Verify learned profile decodes canonical gear & inverted SAS polarity via CanSignals
        CanSignals learnedSig = new CanSignals(unk, false);
        byte[] unkGearR = new byte[] { 0x00, 0x00, (byte) 0x20, 0x00, 0x00, 0x00, 0x00, 0x00 };
        learnedSig.onRecord(0x33, unkGearR, 0, 8, 100L);
        check(learnedSig.snapshot().gear == 7, "learned R(2) maps to canonical 7");
        byte[] unkGearD = new byte[] { 0x00, 0x00, (byte) 0x40, 0x00, 0x00, 0x00, 0x00, 0x00 };
        learnedSig.onRecord(0x33, unkGearD, 0, 8, 110L);
        check(learnedSig.snapshot().gear == 5, "learned D(4) maps to canonical 5");
        byte[] unkGearOther = new byte[] { 0x00, 0x00, (byte) 0x70, 0x00, 0x00, 0x00, 0x00, 0x00 };
        learnedSig.onRecord(0x33, unkGearOther, 0, 8, 120L);
        check(learnedSig.snapshot().gear == 0x0E, "learned unknown nibble 7 does NOT trigger false R");
        byte[] unkSasRawNeg = new byte[] { (byte) 0x30, (byte) 0xF8, 0x00, 0x07, 0x00, 0x00 }; // -200.0 deg raw -> +200.0 after sign=-1
        learnedSig.onRecord(0x44, unkSasRawNeg, 0, 6, 130L);
        checkClose(learnedSig.snapshot().sasDeg, 200.0, 0.05, "learned inverted SAS sign");

        // 7) CanProfileStore JSON round-trip + learned candidate auto-switch
        CanProfileStore.StoredCanProfile sp = CanProfileStore.StoredCanProfile.fromProfile(unk, "learned", 123456L);
        String json = CanProfileStore.toJson(sp);
        CanProfileStore.StoredCanProfile sp2 = CanProfileStore.parseJson(json);
        check(sp2 != null && "learned".equals(sp2.source) && sp2.fnWhl == 0x77 && sp2.fnSas == 0x44
                && sp2.fnGear == 0x33 && sp2.sasSign == -1 && sp2.gearValR == 2,
                "CanProfileStore round-trip learned");
        VehicleProfile resolved = sp2.resolve(VehicleProfile.NIRO_EV);
        check(resolved.isLearned && resolved.fnWhlSpd11 == 0x77 && resolved.sasSign == -1, "resolved learned profile");

        CanSignals autoToLearned = new CanSignals(VehicleProfile.NIRO_EV, true);
        autoToLearned.setLearnedCandidate(resolved);
        for (int i = 0; i < CanSignals.DEAD_ZERO_THRESHOLD; i++) {
            autoToLearned.onRecord(0x29, zero8, 0, 8, i * 85L);
            autoToLearned.onRecord(0x46, zero8, 0, 8, i * 85L + 1);
            autoToLearned.onRecord(0x77, cn7Whl[i % cn7Whl.length], 0, 8, i * 85L + 2);
            autoToLearned.onRecord(0x44, new byte[] { 0x05, 0x00, 0x00, 0x07, (byte) i, 0x00 }, 0, 6, i * 85L + 3);
        }
        check(autoToLearned.profile().isLearned && autoToLearned.profile().fnWhlSpd11 == 0x77,
                "auto-detect switches to saved learned candidate");

        // 8) CanLearner on CN7/IKPE2 layout and Niro EV layout
        VehicleProfile cn7Learned = runCanLearnerScenario(
                0x5E, 1, 0, 0, 7, 6, 5,
                0x53, 1, 0x6E, VehicleProfile.NIRO_EV);
        check(cn7Learned != null && cn7Learned.fnGear == 0x5E && cn7Learned.gearByteIndex == 1
                && cn7Learned.gearBitShift == 0 && cn7Learned.fnSas11 == 0x53 && cn7Learned.fnWhlSpd11 == 0x6E
                && cn7Learned.sasSign == 1, "CanLearner discovers CN7/IKPE2 map");

        VehicleProfile niroLearned = runCanLearnerScenario(
                0x21, 1, 3, 0, 7, 6, 5,
                0x46, 1, 0x29, VehicleProfile.NIRO_EV);
        check(niroLearned != null && niroLearned.fnGear == 0x21 && niroLearned.gearByteIndex == 1
                && niroLearned.gearBitShift == 3 && niroLearned.fnSas11 == 0x46 && niroLearned.fnWhlSpd11 == 0x29
                && niroLearned.sasSign == 1, "CanLearner discovers Niro EV map");

        System.out.println("HostTests: multi-profile auto-detect & CanLearner OK");
    }

    private static VehicleProfile runCanLearnerScenario(
            int fnGear, int gByte, int gShift, int vP, int vR, int vN, int vD,
            int fnSas, int trueSasSign, int fnWhl, VehicleProfile base) {
        CanLearner lr = new CanLearner(base == VehicleProfile.CN7 ? base : null);
        long t = 1000L;
        lr.start(t);
        int noiseFn = 0x1A;
        byte[] gBuf = new byte[8];
        byte[] sBuf = new byte[6];
        byte[] wBuf = new byte[8];
        byte[] nBuf = new byte[8];

        int tickIdx = 0;
        while (lr.isActive() && tickIdx < 800) {
            int st = lr.step();
            int gVal = vP;
            double sasPhysDeg = 0.0; // physical left = +
            double spdKph = 0.0;
            boolean revActive = false;

            if (st == CanLearner.STEP_GEAR_P || st == CanLearner.STEP_GEAR_P2) {
                gVal = vP;
            } else if (st == CanLearner.STEP_GEAR_R) {
                gVal = vR;
                revActive = true;
            } else if (st == CanLearner.STEP_GEAR_N) {
                gVal = vN;
                revActive = base == VehicleProfile.CN7;
            } else if (st == CanLearner.STEP_GEAR_D) {
                gVal = vD;
                revActive = base == VehicleProfile.CN7;
            } else if (st == CanLearner.STEP_SAS_CENTER) {
                sasPhysDeg = 0.0;
            } else if (st == CanLearner.STEP_SAS_LEFT) {
                sasPhysDeg = 200.0;
            } else if (st == CanLearner.STEP_SAS_RIGHT) {
                sasPhysDeg = -200.0;
            } else if (st == CanLearner.STEP_WHL_DRIVE || st == CanLearner.STEP_WHL_REV) {
                // Move for 6 ticks, then stop for 10 ticks
                int phase = tickIdx % 18;
                spdKph = (phase < 6) ? 4.0 : 0.0;
            }

            // Fill frames
            for (int k = 0; k < 8; k++) gBuf[k] = 0;
            gBuf[gByte] = (byte) ((gVal & 0x0F) << gShift);

            int rawSas = (int) Math.round(sasPhysDeg * trueSasSign * 10.0);
            sBuf[0] = (byte) (rawSas & 0xFF);
            sBuf[1] = (byte) ((rawSas >> 8) & 0xFF);
            sBuf[2] = 0x00;
            sBuf[3] = 0x07;
            sBuf[4] = (byte) (tickIdx & 0xFF);
            sBuf[5] = (byte) ((tickIdx * 7) & 0xFF);

            int rawW = (int) Math.round(spdKph / 0.03125);
            int alive = (tickIdx & 3) << 14;
            for (int k = 0; k < 4; k++) {
                int w = (rawW & 0x3FFF) | alive;
                wBuf[k * 2] = (byte) (w & 0xFF);
                wBuf[k * 2 + 1] = (byte) ((w >> 8) & 0xFF);
            }

            // Noise counter frame changes every tick (must be ignored by CanLearner)
            nBuf[0] = (byte) tickIdx;
            nBuf[1] = (byte) (tickIdx * 3);
            nBuf[2] = (byte) (tickIdx >> 1);
            nBuf[3] = 0x07;

            lr.onRecord(noiseFn, nBuf, 0, 8, t);
            lr.onRecord(fnGear, gBuf, 0, 8, t + 1);
            lr.onRecord(fnSas, sBuf, 0, 6, t + 2);
            lr.onRecord(fnWhl, wBuf, 0, 8, t + 3);
            lr.tick(t + 10, revActive);

            t += 150L;
            tickIdx++;
        }
        check(lr.isDone(), "CanLearner failed (step=" + lr.step() + "): " + lr.failReason());
        return lr.buildLearnedProfile(base);
    }

    private static void testCanIncompatibilityGuard() {
        // 1) Exact IKPE2 garbage 0x29 payloads must be rejected
        CanSignals.Snapshot ik1 = new CanSignals.Snapshot();
        ik1.gear = 0;
        ik1.whlFl = 305.969;
        ik1.whlFr = 0.0;
        ik1.whlRl = 391.969;
        ik1.whlRr = 3.281;
        ik1.sasDeg = 0.0;
        check(!OdometryTracker.isWheelSamplePlausible(ik1), "IKPE2 0x29 sample #1 rejected");

        CanSignals.Snapshot ik2 = new CanSignals.Snapshot();
        ik2.gear = 0;
        ik2.whlRl = 483.812;
        ik2.whlRr = 3.281;
        ik2.sasDeg = 0.0;
        check(!OdometryTracker.isWheelSamplePlausible(ik2), "IKPE2 0x29 sample #2 (rear NaN front) rejected");

        // Valid Niro EV highway & tight low-speed turns must pass
        CanSignals.Snapshot hwy = new CanSignals.Snapshot();
        hwy.gear = 5;
        hwy.whlFl = 110.2;
        hwy.whlFr = 109.8;
        hwy.whlRl = 110.0;
        hwy.whlRr = 109.7;
        check(OdometryTracker.isWheelSamplePlausible(hwy), "Niro EV 110 kph highway passes");

        CanSignals.Snapshot turn = new CanSignals.Snapshot();
        turn.gear = 7;
        turn.whlRl = 4.0;
        turn.whlRr = 6.5;
        check(OdometryTracker.isWheelSamplePlausible(turn), "tight low-speed turn (NaN front) passes");

        // 2) Single bad sample does NOT latch canIncompatible, skips integration, subsequent valid resumes
        OdometryTracker o1 = new OdometryTracker();
        CanSignals.Snapshot s = new CanSignals.Snapshot();
        s.gear = 5;
        s.sasDeg = 0.0;
        s.whlRl = 3.6;
        s.whlRr = 3.6;
        o1.onTelemetry(CanSignals.FN_WHL_SPD11, s, 1000L);
        o1.onTelemetry(CanSignals.FN_WHL_SPD11, ik1, 1100L);
        check(!o1.isCanIncompatible(), "single bad sample does not latch canIncompatible");
        check(o1.invalidWhlCount() == 1 && o1.validWhlCount() == 1, "counts tracked on single bad");
        o1.onTelemetry(CanSignals.FN_WHL_SPD11, s, 1200L);
        o1.onTelemetry(CanSignals.FN_WHL_SPD11, s, 1300L);
        OdometryTracker.Pose p1 = new OdometryTracker.Pose();
        o1.latest(p1);
        check(!p1.canIncompatible && p1.x > 0.05 && p1.x < 0.25, "resumes cleanly after single glitch: " + p1.x);

        // 3) 3 consecutive bad samples latch canIncompatible, freeze pose at (0,0,0), propagate in poseAt, protect OnlineSteerCalibrator
        OdometryTracker o2 = new OdometryTracker();
        OnlineSteerCalibrator cal = new OnlineSteerCalibrator();
        for (int i = 0; i < OdometryTracker.CAN_INCOMPAT_THRESHOLD; i++) {
            CanSignals.Snapshot bad = (i % 2 == 0) ? ik1 : ik2;
            o2.onTelemetry(CanSignals.FN_WHL_SPD11, bad, 2000L + i * 85L);
            cal.onTelemetry(CanSignals.FN_WHL_SPD11, bad);
        }
        check(o2.isCanIncompatible(), "latches canIncompatible after 3 bad samples");
        check(cal.ratioSamples() == 0 && cal.offsetSamples() == 0, "OnlineSteerCalibrator ignores implausible WHL");

        OdometryTracker.Pose pMid = new OdometryTracker.Pose();
        o2.poseAt(2120L, pMid);
        check(pMid.canIncompatible, "poseAt propagates canIncompatible across interpolated span");
        checkClose(pMid.x, 0.0, 1e-6, "frozen x == 0");
        checkClose(pMid.y, 0.0, 1e-6, "frozen y == 0");
        checkClose(pMid.psi, 0.0, 1e-6, "frozen psi == 0");
        checkClose(pMid.speedKph, 0.0, 1e-6, "frozen speedKph == 0");

        // 4) Recovery after 3 consecutive valid samples
        o2.onTelemetry(CanSignals.FN_WHL_SPD11, s, 3000L);
        o2.onTelemetry(CanSignals.FN_WHL_SPD11, s, 3085L);
        check(o2.isCanIncompatible(), "stays latched until 3rd consecutive valid sample");
        o2.onTelemetry(CanSignals.FN_WHL_SPD11, s, 3170L);
        check(!o2.isCanIncompatible(), "clears canIncompatible after 3 consecutive valid samples");
        System.out.println("HostTests: CAN incompatibility guard OK");
    }

    private static void testPreviewSizePlatformPolicy() {
        int[] niroDef = VavCalibration.resolvePreviewSize("default", "tcc897x");
        check(niroDef != null && niroDef[0] == 720 && niroDef[1] == 480, "tcc897x default -> 720x480");
        int[] g70Def = VavCalibration.resolvePreviewSize("default", "tcc803x");
        check(g70Def != null && g70Def[0] == 1280 && g70Def[1] == 720, "tcc803x default -> 1280x720");
        check(VavCalibration.resolvePreviewSize("default", "other_soc") == null, "unknown platform default -> null");
        check(VavCalibration.resolvePreviewSize(null, "") == null, "empty platform default -> null");
        int[] ov1 = VavCalibration.resolvePreviewSize("1280x720", "tcc897x");
        check(ov1 != null && ov1[0] == 1280 && ov1[1] == 720, "explicit 1280x720 overrides tcc897x");
        int[] ov2 = VavCalibration.resolvePreviewSize("720x480", "tcc803x");
        check(ov2 != null && ov2[0] == 720 && ov2[1] == 480, "explicit 720x480 overrides tcc803x");
        int[] ov3 = VavCalibration.resolvePreviewSize("640x480", "tcc897x");
        check(ov3 != null && ov3[0] == 640 && ov3[1] == 480, "explicit 640x480");
        int[] ov4 = VavCalibration.resolvePreviewSize("800x480", "tcc803x");
        check(ov4 != null && ov4[0] == 800 && ov4[1] == 480, "explicit 800x480");
        System.out.println("HostTests: preview_size platform policy OK");
    }

    private static void testVehicleProfileAndIkpe2CanDecoding() {
        check(VehicleProfile.forDevice("DE22EV.KOR.S5W_M.V039.001.260902", "tcc897x") == VehicleProfile.NIRO_EV,
                "DE22EV/tcc897x resolves NIRO_EV");
        check(VehicleProfile.forDevice("IKPE2.KOR.0000.V040.001.261103", "tcc803x") == VehicleProfile.IKPE2,
                "IKPE2/tcc803x resolves IKPE2");
        check(VehicleProfile.forDevice("OTHER", "tcc803x") == VehicleProfile.IKPE2,
                "tcc803x board resolves IKPE2");
        check(VehicleProfile.forDevice("", "") == VehicleProfile.NIRO_EV,
                "empty device resolves NIRO_EV");

        // 2) Authentic IKPE2 CAN records (0x6E WHL, 0x53 SAS, 0x5E GEAR) + OdometryTracker integration
        final CanSignals ikSig = new CanSignals(VehicleProfile.IKPE2, false);
        final OdometryTracker ikOdom = new OdometryTracker();
        ikOdom.setVehicleProfile(VehicleProfile.IKPE2);
        final int[] lastRawFn = new int[] { -1 };
        ikSig.setSink(new CanSignals.TelemetrySink() {
            @Override
            public void onRelevantRecord(int fn, CanSignals.Snapshot snap, long tMs) {
                lastRawFn[0] = snap.rawFn;
                ikOdom.onTelemetry(fn, snap, tMs);
            }
        });

        byte[] g7 = new byte[] { 0x00, 0x47, (byte) 0x80, (byte) 0xFF, 0x4C, 0x00, 0x00, (byte) 0xB4 };
        byte[] g5 = new byte[] { 0x00, 0x45, (byte) 0x80, (byte) 0xFF, 0x4F, 0x00, 0x00, 0x68 };
        byte[] g0 = new byte[] { 0x00, 0x40, (byte) 0x88, (byte) 0xFF, 0x4E, 0x3C, 0x05, 0x08 };
        byte[] sasNeg = new byte[] { (byte) 0xB1, (byte) 0xFF, 0x05, 0x07, (byte) 0xA2, 0x3B }; // -7.9 deg, spd=20
        byte[] sasFullL = new byte[] { 0x68, 0x11, 0x02, 0x07, 0x00, 0x00 }; // +445.6 deg
        byte[] sasFullR = new byte[] { (byte) 0x90, (byte) 0xEE, 0x00, 0x07, 0x00, 0x00 }; // -446.4 deg
        byte[] whlZero = new byte[] { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
        byte[] whl5k = new byte[] { (byte) 0xA0, 0x00, (byte) 0xA0, 0x00, (byte) 0xA0, 0x00, (byte) 0xA0, 0x00 }; // 5.0 kph

        ikSig.onRecord(0x5E, g0, 0, g0.length, 900L);
        check(lastRawFn[0] == 0x5E && ikSig.snapshot().gear == 0, "IKPE2 P=0 decoded");
        ikSig.onRecord(0x5E, g7, 0, g7.length, 950L);
        check(ikSig.snapshot().gear == 7, "IKPE2 R=7 decoded");
        ikSig.onRecord(0x53, sasFullL, 0, sasFullL.length, 960L);
        checkClose(ikSig.snapshot().sasDeg, 445.6, 0.05, "IKPE2 SAS +445.6 deg");
        ikSig.onRecord(0x53, sasFullR, 0, sasFullR.length, 970L);
        checkClose(ikSig.snapshot().sasDeg, -446.4, 0.05, "IKPE2 SAS -446.4 deg");
        ikSig.onRecord(0x53, sasNeg, 0, sasNeg.length, 980L);
        checkClose(ikSig.snapshot().sasDeg, -7.9, 0.05, "IKPE2 SAS -7.9 deg");
        check(ikSig.snapshot().sasSpd == 20, "IKPE2 sasSpd=20");

        for (int i = 0; i <= 10; i++) {
            ikSig.onRecord(0x6E, whl5k, 0, whl5k.length, 1000L + i * 100L);
        }
        check(lastRawFn[0] == 0x6E, "rawFn preserves 0x6E wire fn");
        OdometryTracker.Pose pRev = new OdometryTracker.Pose();
        ikOdom.latest(pRev);
        check(!ikOdom.isCanIncompatible() && !pRev.canIncompatible, "IKPE2 odometry not marked incompatible");
        check(pRev.x < -1.30 && pRev.x > -1.48, "IKPE2 reverse ~1.39m: " + pRev.x);

        ikSig.onRecord(0x5E, g5, 0, g5.length, 2100L);
        check(ikSig.snapshot().gear == 5, "IKPE2 D=5 decoded");
        ikSig.onRecord(0x6E, whlZero, 0, whlZero.length, 2150L);
        for (int i = 0; i <= 5; i++) {
            ikSig.onRecord(0x6E, whl5k, 0, whl5k.length, 2200L + i * 100L);
        }
        OdometryTracker.Pose pFwd = new OdometryTracker.Pose();
        ikOdom.latest(pFwd);
        check(pFwd.x > pRev.x + 0.55, "IKPE2 D forward moves +x: " + pFwd.x);

        String sum = ikSig.summaryText();
        check(sum.contains("can_profile=ikpe2")
                && sum.contains("WHL_SPD11(0x6E)")
                && sum.contains("SAS11(0x53)")
                && sum.contains("GEAR(0x5E)"),
                "IKPE2 summary formatting: " + sum);

        // 3) Zero-alloc runtime auto-detect switches NIRO_EV -> IKPE2 on authentic G70 bus,
        //    and stays NIRO_EV on authentic DE22EV bus.
        byte[] garbage0x29 = new byte[] { 0x3F, 0x1D, 0x00, 0x00, (byte) 0x8E, 0x6F, 0x69, 0x00 };
        CanSignals autoSwitch = new CanSignals(VehicleProfile.NIRO_EV, true);
        for (int i = 0; i < 3; i++) {
            check(autoSwitch.profile() == VehicleProfile.NIRO_EV, "still NIRO_EV before 3rd full evidence packet");
            autoSwitch.onRecord(0x29, garbage0x29, 0, garbage0x29.length, 100L + i * 85L);
            autoSwitch.onRecord(0x53, sasNeg, 0, sasNeg.length, 101L + i * 85L);
            autoSwitch.onRecord(0x6E, whl5k, 0, whl5k.length, 102L + i * 85L);
        }
        check(autoSwitch.profile() == VehicleProfile.IKPE2, "auto-detect switched to IKPE2 after 3 bad 0x29 + good 0x6E/0x53");

        CanSignals stayNiro = new CanSignals(VehicleProfile.NIRO_EV, true);
        byte[] validNiro0x29 = new byte[] { 0x40, 0x00, 0x40, 0x00, 0x40, 0x00, 0x40, 0x00 };
        for (int i = 0; i < 5; i++) {
            stayNiro.onRecord(0x29, validNiro0x29, 0, validNiro0x29.length, 100L + i * 85L);
            stayNiro.onRecord(0x6E, whl5k, 0, whl5k.length, 101L + i * 85L);
            stayNiro.onRecord(0x53, sasNeg, 0, sasNeg.length, 102L + i * 85L);
        }
        check(stayNiro.profile() == VehicleProfile.NIRO_EV, "valid 0x29 keeps NIRO_EV locked");

        // 4) IKPE2 G70 optical projection, mesh caching, and lowered SoftAVCEncoder bitrate policy
        double[] uvG70 = new double[2];
        check(VavCalibration.projectGroundToImage(VehicleProfile.IKPE2, VehicleProfile.IKPE2.camX - 0.5, 0.0, 2.0, uvG70),
                "IKPE2 d=0.5m projects");
        check(uvG70[1] >= 555.0 && uvG70[1] <= 570.0, "IKPE2 d=0.5m v in [555,570]: " + uvG70[1]);
        check(VavCalibration.projectGroundToImage(VehicleProfile.IKPE2, VehicleProfile.IKPE2.camX - 1.0, 0.0, 2.0, uvG70),
                "IKPE2 d=1.0m projects");
        check(uvG70[1] >= 454.0 && uvG70[1] <= 468.0, "IKPE2 d=1.0m v in [454,468]: " + uvG70[1]);
        check(VavCalibration.projectGroundToImage(VehicleProfile.IKPE2, VehicleProfile.IKPE2.camX - 3.0, 0.0, 2.0, uvG70),
                "IKPE2 d=3.0m projects");
        check(uvG70[1] >= 348.0 && uvG70[1] <= 362.0, "IKPE2 d=3.0m v in [348,362]: " + uvG70[1]);

        VavMesh g70Mesh = VavMesh.forProfileAndPitch(VehicleProfile.IKPE2, 2.0);
        check(g70Mesh.vehicleProfile == VehicleProfile.IKPE2, "IKPE2 mesh vehicleProfile");
        check(g70Mesh.fuse.indexCount > 100 && g70Mesh.wedge.indexCount > 50,
                "IKPE2 mesh indices non-empty fuse=" + g70Mesh.fuse.indexCount + " wedge=" + g70Mesh.wedge.indexCount);
        check(g70Mesh.fuse.maxXv < -1.05f, "IKPE2 fuse behind camX=-1.055: " + g70Mesh.fuse.maxXv);
        check(g70Mesh == VavMesh.forProfileAndPitch(VehicleProfile.IKPE2, 2.0), "IKPE2 mesh cached");
        check(VavMesh.get().vehicleProfile == VehicleProfile.NIRO_EV, "NIRO_EV singleton get() preserved");
        check(RecordingPolicy.SW_PRIMARY_BITRATE == 550_000, "SoftAVCEncoder primary bitrate lowered to 550kbps");

        System.out.println("HostTests: VehicleProfile & IKPE2 CAN/optics OK");
    }

    private static void testCalibrationOverride() throws Exception {
        // 1) Valid partial JSON override for de22ev
        String partial = "{ \"enabled\": true, \"profile_id\": \"de22ev\", "
                + "\"pitch_deg\": 41.5, \"cam_z\": 0.90, \"bumper_v_edge\": 615.0, \"bumper_v_arch\": 18.0 }";
        VehicleProfile ov = CalibrationOverride.parseAndApply(VehicleProfile.NIRO_EV, partial);
        check(ov != VehicleProfile.NIRO_EV && ov.isOverride, "override returns new overridden profile");
        check("de22ev".equals(ov.id), "override preserves de22ev id");
        checkClose(ov.pitchDeg, 41.5, 1e-4, "override pitchDeg");
        checkClose(ov.camZ, 0.90, 1e-4, "override camZ");
        checkClose(ov.bumperVEdge, 615.0, 1e-4, "override bumperVEdge");
        checkClose(ov.bumperVArch, 18.0, 1e-4, "override bumperVArch");
        checkClose(ov.fx, VehicleProfile.NIRO_EV.fx, 1e-4, "unspecified fx preserved from base");
        check(ov.fnWhlSpd11 == VehicleProfile.NIRO_EV.fnWhlSpd11, "CAN mapping preserved");

        VavMesh defMesh = VavMesh.get();
        VavMesh ovMesh = VavMesh.forProfileAndPitch(ov, 0.0);
        check(ovMesh != defMesh && ovMesh.vehicleProfile == ov && ovMesh.fuse.indexCount > 100,
                "VavMesh builds separate cached mesh for override: " + ovMesh.fuse.indexCount);
        check(VavMesh.forProfileAndPitch(ov, 0.0) == ovMesh, "VavMesh caches identical override geometry");

        // 2) Profile mismatch & disabled & wildcard
        String wrongProf = "{ \"profile_id\": \"ikpe2\", \"pitch_deg\": 20.0 }";
        check(CalibrationOverride.parseAndApply(VehicleProfile.NIRO_EV, wrongProf) == VehicleProfile.NIRO_EV,
                "mismatched profile_id returns base unchanged");
        check(CalibrationOverride.parseAndApply(VehicleProfile.IKPE2, wrongProf).isOverride,
                "matching ikpe2 profile applies cleanly");

        String wild = "{ \"profile_id\": \"*\", \"yaw_deg\": 0.5 }";
        VehicleProfile wildNiro = CalibrationOverride.parseAndApply(VehicleProfile.NIRO_EV, wild);
        check(wildNiro.isOverride && Math.abs(wildNiro.yawDeg - 0.5f) < 1e-4f, "wildcard profile applies");

        String disabled = "{ \"enabled\": false, \"profile_id\": \"de22ev\", \"pitch_deg\": 41.0 }";
        check(CalibrationOverride.parseAndApply(VehicleProfile.NIRO_EV, disabled) == VehicleProfile.NIRO_EV,
                "enabled=false returns base");

        // 3) Out-of-range clamping & malformed JSON
        String extreme = "{ \"fx\": 99999, \"cam_z\": -5.0, \"pitch_deg\": 999, \"k1\": -9.0 }";
        VehicleProfile clamped = CalibrationOverride.parseAndApply(VehicleProfile.NIRO_EV, extreme);
        check(clamped.isOverride
                && clamped.fx <= 2000.0f && clamped.fx >= 120.0f
                && clamped.camZ >= 0.25f && clamped.camZ <= 2.50f
                && clamped.pitchDeg <= 75.0f && clamped.k1 >= -1.0f,
                "out-of-range values strictly clamped");
        check(CalibrationOverride.parseAndApply(VehicleProfile.NIRO_EV, "{broken") == VehicleProfile.NIRO_EV,
                "malformed JSON safely returns base");
        check(CalibrationOverride.parseAndApply(VehicleProfile.NIRO_EV, "") == VehicleProfile.NIRO_EV,
                "empty JSON safely returns base");

        // 4) toJson roundtrip & file mtime cache / delete revert
        String jsonRt = CalibrationOverride.toJson(ov);
        VehicleProfile rt = CalibrationOverride.parseAndApply(VehicleProfile.NIRO_EV, jsonRt);
        check(rt.sameGeometryAs(ov), "toJson roundtrip preserves all geometry");

        File tmp = File.createTempFile("vav_cal_ov_", ".json");
        try {
            CalibrationOverride.clearCache();
            java.io.FileOutputStream fos = new java.io.FileOutputStream(tmp);
            fos.write(jsonRt.getBytes("UTF-8"));
            fos.close();
            VehicleProfile f1 = CalibrationOverride.loadFromFile(VehicleProfile.NIRO_EV, tmp);
            check(f1.sameGeometryAs(ov), "loadFromFile reads override");
            VehicleProfile f2 = CalibrationOverride.loadFromFile(VehicleProfile.NIRO_EV, tmp);
            check(f2 == f1, "loadFromFile returns cached instance on same mtime/size");

            tmp.delete();
            VehicleProfile f3 = CalibrationOverride.loadFromFile(VehicleProfile.NIRO_EV, tmp);
            check(f3 == VehicleProfile.NIRO_EV && !f3.isOverride, "deleted override file reverts to base");
        } finally {
            if (tmp.exists()) tmp.delete();
            CalibrationOverride.clearCache();
        }
        System.out.println("HostTests: CalibrationOverride OK");
    }

    private static void testOdometryStandstillDeadzone() {
        OdometryTracker odom = new OdometryTracker();
        CanSignals.Snapshot s = new CanSignals.Snapshot();
        OdometryTracker.Pose p = new OdometryTracker.Pose();
        s.gear = 7;
        s.sasDeg = 470.0;
        double[] decay = { 0.19, 0.16, 0.12, 0.09, 0.06, 0.06, 0.06, 0.03 };
        for (int i = 0; i < decay.length; i++) {
            s.whlRl = s.whlRr = decay[i];
            odom.onTelemetry(CanSignals.FN_WHL_SPD11, s, i * 100L);
        }
        odom.latest(p);
        checkClose(p.x, 0.0, 1e-6, "standstill ABS decay (<0.20 kph) produces zero X drift");
        checkClose(p.psi, 0.0, 1e-6, "standstill ABS decay (<0.20 kph) produces zero yaw drift");
        checkClose(p.cumDistM, 0.0, 1e-6, "standstill ABS decay produces zero cumDistM");

        // Reversal still triggers on decay tail, and real movement >= 0.20 kph integrates immediately
        s.gear = 5;
        s.whlRl = s.whlRr = 0.12;
        odom.onTelemetry(CanSignals.FN_WHL_SPD11, s, 900L);
        odom.latest(p);
        check(p.reversalCount == 1, "gear shift on standstill decay tail triggers clean reversal");

        s.sasDeg = 0.0;
        s.whlRl = s.whlRr = 1.80;
        for (int i = 1; i <= 5; i++) {
            odom.onTelemetry(CanSignals.FN_WHL_SPD11, s, 900L + i * 200L);
        }
        odom.latest(p);
        check(p.x > 0.45 && p.cumDistM > 0.45, "real motion >= 0.20 kph integrates forward cleanly: x=" + p.x);
        System.out.println("HostTests: OdometryStandstillDeadzone OK");
    }

    private static void testOdometryAbsTailCut() {
        OdometryTracker odom = new OdometryTracker();
        CanSignals.Snapshot s = new CanSignals.Snapshot();
        OdometryTracker.Pose p = new OdometryTracker.Pose();

        // 1) Genuine deceleration into ABS 60-tooth 1/t timeout tail (dt / dinv < 0.085)
        s.gear = 7;
        s.sasDeg = 0.0;
        s.whlRl = s.whlRr = 1.50;
        odom.onTelemetry(CanSignals.FN_WHL_SPD11, s, 0L);
        s.whlRl = s.whlRr = 0.70; // 250ms, dt/dinv ~ 0.0911 -> still genuine rolling
        odom.onTelemetry(CanSignals.FN_WHL_SPD11, s, 250L);
        odom.latest(p);
        double xBeforeTail = p.x;
        double distBeforeTail = p.cumDistM;
        check(distBeforeTail > 0.03, "initial decel integrates before ABS tail: dist=" + distBeforeTail);

        // Fast 100ms 1/t drops: 0.70 -> 0.50 (dt/dinv=0.0486) -> 0.35 -> 0.25 must freeze x & speedKph
        double[] tail = { 0.50, 0.35, 0.25 };
        for (int i = 0; i < tail.length; i++) {
            s.whlRl = s.whlRr = tail[i];
            odom.onTelemetry(CanSignals.FN_WHL_SPD11, s, 350L + i * 100L);
            odom.latest(p);
            checkClose(p.x, xBeforeTail, 1e-6, "ABS 1/t tail freezes x at step " + i);
            checkClose(p.cumDistM, distBeforeTail, 1e-6, "ABS 1/t tail freezes cumDistM at step " + i);
            checkClose(p.speedKph, 0.0, 1e-6, "ABS 1/t tail zeros pose.speedKph at step " + i);
        }

        // 2) Accelerating exits inAbsTail cleanly and resumes integration
        s.whlRl = s.whlRr = 1.40;
        odom.onTelemetry(CanSignals.FN_WHL_SPD11, s, 650L);
        odom.latest(p);
        check(p.x < xBeforeTail - 0.02 && p.speedKph > 1.39, "accelerating exits ABS tail: x=" + p.x);

        // Re-enter ABS tail then verify gear reversal clears inAbsTail
        s.whlRl = s.whlRr = 0.45;
        odom.onTelemetry(CanSignals.FN_WHL_SPD11, s, 750L);
        odom.latest(p);
        checkClose(p.speedKph, 0.0, 1e-6, "re-entered ABS tail at 0.45 kph");
        double xAtShift = p.x;
        s.gear = 5;
        s.whlRl = s.whlRr = 0.15;
        odom.onTelemetry(CanSignals.FN_WHL_SPD11, s, 850L);
        s.whlRl = s.whlRr = 1.20;
        odom.onTelemetry(CanSignals.FN_WHL_SPD11, s, 950L);
        odom.latest(p);
        check(p.reversalCount == 1 && p.x > xAtShift + 0.01 && p.speedKph > 1.19,
                "gear reversal clears ABS tail and moves forward");

        // 3) Genuine slow deceleration (250ms intervals, dt/dinv > 0.20 > 0.085) must NOT be cut
        OdometryTracker gentle = new OdometryTracker();
        CanSignals.Snapshot sg = new CanSignals.Snapshot();
        OdometryTracker.Pose pg = new OdometryTracker.Pose();
        sg.gear = 7;
        sg.sasDeg = 0.0;
        double[] slowDecel = { 0.70, 0.60, 0.50 };
        double prevDist = 0.0;
        for (int i = 0; i < slowDecel.length; i++) {
            sg.whlRl = sg.whlRr = slowDecel[i];
            gentle.onTelemetry(CanSignals.FN_WHL_SPD11, sg, i * 250L);
            gentle.latest(pg);
            if (i > 0) {
                check(pg.cumDistM > prevDist + 0.02 && pg.speedKph > 0.45,
                        "genuine gentle decel not cut at step " + i + ": dist=" + pg.cumDistM);
            }
            prevDist = pg.cumDistM;
        }
        System.out.println("HostTests: OdometryAbsTailCut OK");
    }

    private static void testGlslShaderSanity() throws Exception {
        File rendererFile = new File("vav-probe/src/dev/hkgvav/probe/VavGlRenderer.java");
        check(rendererFile.isFile(), "VavGlRenderer.java exists for GLSL sanity check");
        byte[] bytes = new byte[(int) rendererFile.length()];
        FileInputStream fis = new FileInputStream(rendererFile);
        try {
            int off = 0;
            while (off < bytes.length) {
                int r = fis.read(bytes, off, bytes.length - off);
                if (r < 0) break;
                off += r;
            }
        } finally {
            fis.close();
        }
        String src = new String(bytes, "UTF-8");

        Pattern shaderPat = Pattern.compile(
                "private\\s+static\\s+final\\s+String\\s+((?:VS|FS)_[A-Z0-9_]+)\\s*=\\s*(.*?)\\n\\s*\\+\\s*\"\\}\\s*\\\\n\";",
                Pattern.DOTALL);
        Pattern litPat = Pattern.compile("\"((?:\\\\.|[^\"\\\\])*)\"");
        Pattern declPat = Pattern.compile(
                "^(?:const\\s+)?(?:bool|int|float|vec2|vec3|vec4|mat4)\\s+([A-Za-z_][A-Za-z0-9_]*)\\b");

        Matcher m = shaderPat.matcher(src);
        int shaderCount = 0;
        while (m.find()) {
            String name = m.group(1);
            String rawBlock = m.group(0);
            StringBuilder glsl = new StringBuilder();
            Matcher lm = litPat.matcher(rawBlock);
            while (lm.find()) {
                glsl.append(lm.group(1).replace("\\n", "\n").replace("\\\"", "\""));
            }
            String code = glsl.toString();
            check(code.contains("void main("), name + " has void main()");
            if (name.startsWith("VS_")) {
                check(code.contains("gl_Position"), name + " writes gl_Position");
            } else {
                check(code.contains("gl_FragColor"), name + " writes gl_FragColor");
            }

            List<Set<String>> scopes = new ArrayList<Set<String>>();
            scopes.add(new HashSet<String>());
            String[] lines = code.split("\\n");
            for (int li = 0; li < lines.length; li++) {
                String trimmed = lines[li].trim();
                int slComment = trimmed.indexOf("//");
                if (slComment >= 0) {
                    trimmed = trimmed.substring(0, slComment).trim();
                }
                if (trimmed.length() == 0 || trimmed.startsWith("#")) {
                    continue;
                }
                int eqIdx = trimmed.indexOf('=');
                String head = (eqIdx >= 0) ? trimmed.substring(0, eqIdx) : trimmed;
                if (head.indexOf('(') < 0) {
                    Matcher dm = declPat.matcher(trimmed);
                    if (dm.find()) {
                        String var = dm.group(1);
                        Set<String> curScope = scopes.get(scopes.size() - 1);
                        check(!curScope.contains(var),
                                name + " redeclared symbol '" + var + "' at line " + (li + 1));
                        curScope.add(var);
                    }
                }
                for (int ci = 0; ci < trimmed.length(); ci++) {
                    char c = trimmed.charAt(ci);
                    if (c == '{') {
                        scopes.add(new HashSet<String>());
                    } else if (c == '}') {
                        check(scopes.size() > 1, name + " unmatched closing brace at line " + (li + 1));
                        scopes.remove(scopes.size() - 1);
                    }
                }
            }
            check(scopes.size() == 1, name + " balanced braces (remaining=" + (scopes.size() - 1) + ")");
            shaderCount++;
        }
        check(shaderCount >= 12, "verified all GLSL shaders in VavGlRenderer: " + shaderCount);
        System.out.println("HostTests: GLSL shader sanity (" + shaderCount + " shaders) OK");
    }
}
