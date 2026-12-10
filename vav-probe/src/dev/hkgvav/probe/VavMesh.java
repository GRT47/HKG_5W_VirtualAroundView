package dev.hkgvav.probe;

/**
 * Precomputed static BEV ground-to-camera projection meshes and right-pane 1 m grid geometry.
 * Eliminates all per-pixel Kannala-Brandt fisheye atan/sqrt/exp math on Mali-400 MP2.
 * Pure Java (host-testable without Android dependencies).
 */
public final class VavMesh {
    public static final int FUSE_NX = 24;
    public static final int FUSE_NY = 28;
    public static final int FUSE_FLOATS_PER_VERT = 7; // xv, yv, uN, vN, baseAlpha, bumperMargin, qDepth

    public static final int WEDGE_NX = 16;
    public static final int WEDGE_NY = 20;
    public static final int WEDGE_FLOATS_PER_VERT = 5; // ndcX, ndcY, uN, vN, wedgeAlpha

    public static final float VAV_X_MIN = -3.8f;
    public static final float VAV_X_MAX = 5.2f;
    public static final float VAV_Y_HALF = 4.0f;
    public static final float FUSE_MAX_ALPHA = 0.74f;

    public static final class FuseMesh {
        public final float[] vertices;
        public final short[] indices;
        public final int vertexCount;
        public final int indexCount;
        public final float minXv;
        public final float maxXv;
        public final float minYv;
        public final float maxYv;

        FuseMesh(float[] vertices, short[] indices, int vertexCount,
                 float minXv, float maxXv, float minYv, float maxYv) {
            this.vertices = vertices;
            this.indices = indices;
            this.vertexCount = vertexCount;
            this.indexCount = indices.length;
            this.minXv = minXv;
            this.maxXv = maxXv;
            this.minYv = minYv;
            this.maxYv = maxYv;
        }
    }

    public static final class WedgeMesh {
        public final float[] vertices;
        public final short[] indices;
        public final int vertexCount;
        public final int indexCount;

        WedgeMesh(float[] vertices, short[] indices, int vertexCount) {
            this.vertices = vertices;
            this.indices = indices;
            this.vertexCount = vertexCount;
            this.indexCount = indices.length;
        }
    }

    private static volatile VavMesh zeroInstance;
    private static VehicleProfile cachedProfile;
    private static int cachedPitchKey = Integer.MIN_VALUE;
    private static VavMesh cachedPitchMesh;

    public final VehicleProfile vehicleProfile;
    public final float pitchOffsetDeg;
    public final FuseMesh fuse;
    public final WedgeMesh wedge;
    public final float[] gridLines;
    public final int gridVertexCount;

    public static synchronized VavMesh get() {
        return forProfileAndPitch(VehicleProfile.NIRO_EV, 0.0);
    }

    public static synchronized VavMesh forPitchOffset(double pitchOffsetDeg) {
        return forProfileAndPitch(VehicleProfile.NIRO_EV, pitchOffsetDeg);
    }

    public static synchronized VavMesh forProfileAndPitch(VehicleProfile vp, double pitchOffsetDeg) {
        VehicleProfile p = (vp != null) ? vp : VehicleProfile.NIRO_EV;
        double clamped = clamp(pitchOffsetDeg, -4.0, 4.0);
        int key = (int) Math.round(clamped * 10.0);
        if (p == VehicleProfile.NIRO_EV && !p.isOverride && key == 0) {
            if (zeroInstance == null) {
                zeroInstance = new VavMesh(p, 0.0);
            }
            return zeroInstance;
        }
        if (cachedPitchMesh != null && cachedProfile != null && cachedProfile.sameGeometryAs(p) && cachedPitchKey == key) {
            return cachedPitchMesh;
        }
        VavMesh built = new VavMesh(p, key / 10.0);
        cachedProfile = p;
        cachedPitchKey = key;
        cachedPitchMesh = built;
        return built;
    }

    private VavMesh(VehicleProfile vp, double pitchOffsetDeg) {
        this.vehicleProfile = vp;
        this.pitchOffsetDeg = (float) pitchOffsetDeg;
        this.fuse = buildFuseMesh(vp, pitchOffsetDeg);
        this.wedge = buildWedgeMesh(vp, pitchOffsetDeg);
        this.gridLines = buildGridLines();
        this.gridVertexCount = this.gridLines.length / 2;
    }

    private static FuseMesh buildFuseMesh(VehicleProfile vp, double pitchOffsetDeg) {
        int rows = FUSE_NX + 1;
        int cols = FUSE_NY + 1;
        int vCount = rows * cols;
        float[] verts = new float[vCount * FUSE_FLOATS_PER_VERT];
        boolean[] valid = new boolean[vCount];
        boolean[] hasAlpha = new boolean[vCount];
        boolean[] aboveBumper = new boolean[vCount];

        double[] uv = new double[2];
        for (int i = 0; i < rows; i++) {
            double t = (double) i / FUSE_NX;
            double dBeh = 0.20 + (1.75 - 0.20) * Math.pow(t, 1.50);
            double xv = vp.camX - dBeh;
            for (int j = 0; j < cols; j++) {
                double ty = -1.0 + 2.0 * j / FUSE_NY;
                double yv = 1.65 * (0.65 * ty + 0.35 * ty * ty * ty);

                int idx = i * cols + j;
                int base = idx * FUSE_FLOATS_PER_VERT;
                verts[base] = (float) xv;
                verts[base + 1] = (float) yv;

                if (VavCalibration.projectGroundToImage(vp, xv, yv, pitchOffsetDeg, uv)) {
                    double uPx = uv[0];
                    double vPx = uv[1];
                    double uN = clamp(uPx / VavCalibration.IMG_W, 0.0, 1.0);
                    double vN = clamp(1.0 - (vPx / VavCalibration.IMG_H), 0.0, 1.0);
                    double sx = (uPx - 640.0) / 640.0;
                    double bumperV = vp.bumperVEdge + vp.bumperVArch * (1.0 - sx * sx);
                    double bumperMargin = bumperV - vPx;

                    boolean inBounds = (uPx >= 24.0 && uPx <= 1255.0 && vPx >= vp.minVPx);
                    double nearFade = smoothstep(0.20, 0.36, dBeh);
                    double farFade = 1.0 - smoothstep(1.20, 1.75, dBeh);
                    double sideFade = 1.0 - smoothstep(1.20, 1.65, Math.abs(yv));
                    double bmpFade = clamp(bumperMargin / 14.0, 0.0, 1.0);
                    double dq = (dBeh - 0.58) / 0.55;
                    double yq = yv / 1.15;
                    double quality = Math.exp(-(dq * dq) - 0.5 * (yq * yq))
                            * nearFade * farFade * sideFade * bmpFade;
                    double qDepth = inBounds ? clamp(0.95 - 0.90 * quality, 0.05, 0.95) : 0.99;
                    double baseAlpha = inBounds
                            ? clamp(FUSE_MAX_ALPHA * nearFade * farFade * sideFade * bmpFade * (0.35 + 0.65 * Math.exp(-(dq * dq))), 0.0, FUSE_MAX_ALPHA)
                            : 0.0;

                    verts[base + 2] = (float) uN;
                    verts[base + 3] = (float) vN;
                    verts[base + 4] = (float) baseAlpha;
                    verts[base + 5] = (float) (inBounds ? bumperMargin : Math.min(bumperMargin, -0.5));
                    verts[base + 6] = (float) qDepth;

                    valid[idx] = inBounds;
                    hasAlpha[idx] = baseAlpha >= 0.01;
                    aboveBumper[idx] = bumperMargin > 0.0;
                } else {
                    verts[base + 2] = 0.0f;
                    verts[base + 3] = 0.0f;
                    verts[base + 4] = 0.0f;
                    verts[base + 5] = -1.0f;
                    verts[base + 6] = 0.99f;
                }
            }
        }

        short[] tmpIdx = new short[FUSE_NX * FUSE_NY * 6];
        boolean[] used = new boolean[vCount];
        int k = 0;
        for (int i = 0; i < FUSE_NX; i++) {
            for (int j = 0; j < FUSE_NY; j++) {
                int v00 = i * cols + j;
                int v10 = (i + 1) * cols + j;
                int v01 = v00 + 1;
                int v11 = v10 + 1;

                if (shouldEmitFuseTri(v00, v10, v11, valid, hasAlpha, aboveBumper)) {
                    tmpIdx[k++] = (short) v00;
                    tmpIdx[k++] = (short) v10;
                    tmpIdx[k++] = (short) v11;
                    used[v00] = used[v10] = used[v11] = true;
                }
                if (shouldEmitFuseTri(v00, v11, v01, valid, hasAlpha, aboveBumper)) {
                    tmpIdx[k++] = (short) v00;
                    tmpIdx[k++] = (short) v11;
                    tmpIdx[k++] = (short) v01;
                    used[v00] = used[v11] = used[v01] = true;
                }
            }
        }

        short[] indices = new short[k];
        System.arraycopy(tmpIdx, 0, indices, 0, k);

        float minXv = Float.MAX_VALUE;
        float maxXv = -Float.MAX_VALUE;
        float minYv = Float.MAX_VALUE;
        float maxYv = -Float.MAX_VALUE;
        for (int i = 0; i < vCount; i++) {
            if (!used[i]) continue;
            int base = i * FUSE_FLOATS_PER_VERT;
            float xv = verts[base];
            float yv = verts[base + 1];
            if (xv < minXv) minXv = xv;
            if (xv > maxXv) maxXv = xv;
            if (yv < minYv) minYv = yv;
            if (yv > maxYv) maxYv = yv;
        }
        if (minXv > maxXv) {
            minXv = -3.35f;
            maxXv = -0.95f;
            minYv = -2.40f;
            maxYv = 2.40f;
        }
        return new FuseMesh(verts, indices, vCount, minXv, maxXv, minYv, maxYv);
    }

    private static boolean shouldEmitFuseTri(int a, int b, int c,
                                             boolean[] valid, boolean[] hasAlpha, boolean[] aboveBumper) {
        if (!valid[a] && !valid[b] && !valid[c]) return false;
        if (!hasAlpha[a] && !hasAlpha[b] && !hasAlpha[c]) return false;
        if (!aboveBumper[a] && !aboveBumper[b] && !aboveBumper[c]) return false;
        return true;
    }

    private static WedgeMesh buildWedgeMesh(VehicleProfile vp, double pitchOffsetDeg) {
        int rows = WEDGE_NX + 1;
        int cols = WEDGE_NY + 1;
        int vCount = rows * cols;
        float[] verts = new float[vCount * WEDGE_FLOATS_PER_VERT];
        boolean[] keep = new boolean[vCount];

        double[] uv = new double[2];
        for (int i = 0; i < rows; i++) {
            double t = (double) i / WEDGE_NX;
            double dBeh = 0.18 + (0.82 - 0.18) * Math.pow(t, 1.35);
            double xv = vp.camX - dBeh;
            float ndcY = 2.0f * (float) ((xv - VAV_X_MIN) / (VAV_X_MAX - VAV_X_MIN)) - 1.0f;

            for (int j = 0; j < cols; j++) {
                double ty = -1.0 + 2.0 * j / WEDGE_NY;
                double yv = 1.20 * (0.65 * ty + 0.35 * ty * ty * ty);
                float ndcX = (float) (-yv / VAV_Y_HALF);

                int idx = i * cols + j;
                int base = idx * WEDGE_FLOATS_PER_VERT;
                verts[base] = ndcX;
                verts[base + 1] = ndcY;

                if (VavCalibration.projectGroundToImage(vp, xv, yv, pitchOffsetDeg, uv)) {
                    double uPx = uv[0];
                    double vPx = uv[1];
                    double uN = clamp(uPx / VavCalibration.IMG_W, 0.0, 1.0);
                    double vN = clamp(1.0 - (vPx / VavCalibration.IMG_H), 0.0, 1.0);
                    double sx = (uPx - 640.0) / 640.0;
                    double bumperV = vp.bumperVEdge + vp.bumperVArch * (1.0 - sx * sx);
                    double bumperMargin = bumperV - vPx;

                    boolean inBounds = (uPx >= 28.0 && uPx <= 1252.0 && vPx >= Math.max(310.0, vp.minVPx) && bumperMargin > 0.0);
                    double nearFade = smoothstep(0.18, 0.32, dBeh);
                    double farFade = 1.0 - smoothstep(0.50, 0.82, dBeh);
                    double sideFade = 1.0 - smoothstep(0.75, 1.20, Math.abs(yv));
                    double bmpFade = clamp(bumperMargin / 14.0, 0.0, 1.0);
                    double alpha = inBounds
                            ? 0.78 * nearFade * farFade * sideFade * bmpFade
                            : 0.0;

                    verts[base + 2] = (float) uN;
                    verts[base + 3] = (float) vN;
                    verts[base + 4] = (float) alpha;
                    keep[idx] = alpha >= 0.01;
                } else {
                    verts[base + 2] = 0.0f;
                    verts[base + 3] = 0.0f;
                    verts[base + 4] = 0.0f;
                }
            }
        }

        short[] tmpIdx = new short[WEDGE_NX * WEDGE_NY * 6];
        int k = 0;
        for (int i = 0; i < WEDGE_NX; i++) {
            for (int j = 0; j < WEDGE_NY; j++) {
                int v00 = i * cols + j;
                int v10 = (i + 1) * cols + j;
                int v01 = v00 + 1;
                int v11 = v10 + 1;

                if (keep[v00] || keep[v10] || keep[v11]) {
                    tmpIdx[k++] = (short) v00;
                    tmpIdx[k++] = (short) v10;
                    tmpIdx[k++] = (short) v11;
                }
                if (keep[v00] || keep[v11] || keep[v01]) {
                    tmpIdx[k++] = (short) v00;
                    tmpIdx[k++] = (short) v11;
                    tmpIdx[k++] = (short) v01;
                }
            }
        }
        short[] indices = new short[k];
        System.arraycopy(tmpIdx, 0, indices, 0, k);
        return new WedgeMesh(verts, indices, vCount);
    }

    private static float[] buildGridLines() {
        // 9 horizontal lines (xv = -3..+5) + 7 vertical lines (yv = -3..+3) = 16 lines * 4 floats
        float[] lines = new float[(9 + 7) * 4];
        int p = 0;
        for (int x = -3; x <= 5; x++) {
            float ndcY = 2.0f * (((float) x - VAV_X_MIN) / (VAV_X_MAX - VAV_X_MIN)) - 1.0f;
            lines[p++] = -1.0f;
            lines[p++] = ndcY;
            lines[p++] = 1.0f;
            lines[p++] = ndcY;
        }
        for (int y = -3; y <= 3; y++) {
            float ndcX = -((float) y) / VAV_Y_HALF;
            lines[p++] = ndcX;
            lines[p++] = -1.0f;
            lines[p++] = ndcX;
            lines[p++] = 1.0f;
        }
        return lines;
    }

    private static double smoothstep(double edge0, double edge1, double x) {
        double t = clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
    }

    private static double clamp(double v, double lo, double hi) {
        if (v < lo) return lo;
        if (v > hi) return hi;
        return v;
    }
}
