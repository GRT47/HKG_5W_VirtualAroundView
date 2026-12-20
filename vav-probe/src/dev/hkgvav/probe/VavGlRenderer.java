package dev.hkgvav.probe;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.RectF;
import android.graphics.SurfaceTexture;
import android.graphics.Typeface;
import android.opengl.GLES11Ext;
import android.opengl.GLES20;
import android.opengl.GLUtils;
import android.opengl.Matrix;
import android.os.Build;
import android.os.Handler;
import android.os.SystemClock;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.nio.ShortBuffer;
import java.util.Locale;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;

/**
 * High-FPS Mali-400 MP2 OpenGL ES 2.0 renderer for Virtual Around View (P3 multi-session reuse).
 * Optimizations:
 *  - Precomputed non-uniform BEV vertex meshes (VavMesh) -> zero atan/sqrt/exp in fragment shaders.
 *  - Persistent shaders, 512x512 world FBO, and car/title/HUD textures kept across sessions.
 *  - Pre-warmed OEM car sprite, shadow, and title pill.
 *  - In-GL HUD badge updated via texSubImage2D every 250ms (zero Android View overdraw).
 */
public final class VavGlRenderer {
    public static final float WORLD_SIZE_M = 14.08f;
    public static final int FBO_SIZE = 1024;
    public static final int CELL_PX = 16;
    public static final float CELL_M = WORLD_SIZE_M / (FBO_SIZE / CELL_PX); // 0.22 m/cell
    public static final float ACTIVE_HALF_M = 6.6f;

    public static final float VAV_X_MIN = VavMesh.VAV_X_MIN;
    public static final float VAV_X_MAX = VavMesh.VAV_X_MAX;
    public static final float VAV_Y_HALF = VavMesh.VAV_Y_HALF;

    private static final int HUD_BMP_W = 740;
    private static final int HUD_BMP_H = 36;
    private static final int TITLE_BMP_W = 248;
    private static final int TITLE_BMP_H = 34;
    private static final int REC_BMP_W = 280;
    private static final int REC_BMP_H = 38;
    private static final long MIN_FUSE_INTERVAL_MS = 60L;
    private static final long HUD_UPDATE_INTERVAL_MS = 500L;
    private static final long REC_DONE_SHOW_MS = 3500L;
    private static final int POST_REVERSAL_SKIP_FRAMES = 2;

    private static final Object ASSET_LOCK = new Object();
    private static boolean assetsReady;
    private static Bitmap cachedCarBmp;
    private static Bitmap cachedShadowBmp;
    private static Bitmap cachedTitleBmp;
    private static boolean cachedIsOemCar;

    public interface Callbacks {
        void onSurfaceTextureReady(SurfaceTexture st);
        void onBlackFrameDetected();
        void onFrame30Reached();
        void onGlError(String detail);
    }

    private static final String VS_LIVE =
            "attribute vec2 aPos;\n"
            + "attribute vec2 aTex;\n"
            + "uniform mat4 uTexMatrix;\n"
            + "uniform float uCropSpan;\n"
            + "varying vec2 vTex;\n"
            + "void main() {\n"
            + "  gl_Position = vec4(aPos, 0.0, 1.0);\n"
            + "  float u = 0.5 + (aTex.x - 0.5) * uCropSpan;\n"
            + "  vTex = (uTexMatrix * vec4(u, aTex.y, 0.0, 1.0)).xy;\n"
            + "}\n";

    private static final String FS_LIVE =
            "#extension GL_OES_EGL_image_external : require\n"
            + "precision mediump float;\n"
            + "uniform samplerExternalOES sCam;\n"
            + "varying vec2 vTex;\n"
            + "void main() {\n"
            + "  gl_FragColor = texture2D(sCam, vTex);\n"
            + "}\n";

    private static final String VS_FUSE =
            "attribute vec2 aVehPos;\n"
            + "attribute vec2 aCamUv;\n"
            + "attribute vec3 aMeta;\n"
            + "uniform vec4 uPoseBase;\n"   // wrappedBaseX, wrappedBaseY, cosPsi, sinPsi
            + "uniform float uCamX;\n"
            + "uniform vec2 uCamYawCS;\n"
            + "uniform float uWorldSize;\n"
            + "uniform vec2 uTileOffset;\n"
            + "uniform mat4 uTexMatrix;\n"
            + "uniform float uDepthBias;\n"
            + "varying vec2 vCamUv;\n"
            + "varying vec2 vMeta;\n"
            + "void main() {\n"
            + "  float rx = aVehPos.x - uCamX;\n"
            + "  float ry = aVehPos.y;\n"
            + "  float vx = uCamX + uCamYawCS.x * rx - uCamYawCS.y * ry;\n"
            + "  float vy = uCamYawCS.y * rx + uCamYawCS.x * ry;\n"
            + "  float wx = uPoseBase.x + uPoseBase.z * vx - uPoseBase.w * vy;\n"
            + "  float wy = uPoseBase.y + uPoseBase.w * vx + uPoseBase.z * vy;\n"
            + "  vec2 uv = (vec2(wx, wy) / uWorldSize) - uTileOffset;\n"
            + "  float zWin = clamp(aMeta.z + uDepthBias, 0.02, 0.98);\n"
            + "  gl_Position = vec4(2.0 * uv - 1.0, 2.0 * zWin - 1.0, 1.0);\n"
            + "  vCamUv = (uTexMatrix * vec4(aCamUv, 0.0, 1.0)).xy;\n"
            + "  vMeta = aMeta.xy;\n"
            + "}\n";

    private static final String FS_FUSE =
            "#extension GL_OES_EGL_image_external : require\n"
            + "precision mediump float;\n"
            + "uniform samplerExternalOES sCam;\n"
            + "uniform vec4 uSteps;\n"      // stepXx, stepXy, stepYx, stepYy
            + "uniform float uPremulOut;\n"
            + "varying vec2 vCamUv;\n"
            + "varying vec2 vMeta;\n"
            + "bool isBL(vec3 c) {\n"
            + "  return (c.b > 0.30) && ((c.b - c.r) > 0.13) && ((c.b - c.g) > 0.08);\n"
            + "}\n"
            + "bool isRD(vec3 c) {\n"
            + "  return (c.r > 0.44) && (c.g < 0.46) && (c.b < 0.52) && ((c.r - c.g) > 0.19) && ((c.r - c.b) > 0.18) && ((c.g - c.b) < 0.10);\n"
            + "}\n"
            + "bool isNW(vec3 c) {\n"
            + "  float mx = max(c.r, max(c.g, c.b));\n"
            + "  float mn = min(c.r, min(c.g, c.b));\n"
            + "  return (mn > 0.42) && ((mx - mn) < 0.18);\n"
            + "}\n"
            + "bool isYL(vec3 c) {\n"
            + "  float rg = c.r - c.g;\n"
            + "  float gb = c.g - c.b;\n"
            + "  float rb = c.r - c.b;\n"
            + "  bool warmSat = (rg < 0.16) || ((rg < 0.22) && (gb > 0.26) && (rb > 0.42));\n"
            + "  return (c.r > 0.45) && (c.g > 0.34) && (gb > 0.20) && (rb > 0.26) && ((c.g - c.r) < 0.08) && warmSat;\n"
            + "}\n"
            + "void main() {\n"
            + "  if (vMeta.x < 0.02 || vMeta.y <= 0.0) discard;\n"
            + "  vec4 c0 = texture2D(sCam, vCamUv);\n"
            + "  vec2 d1 = uSteps.xy + uSteps.zw;\n"
            + "  vec2 d2 = uSteps.xy - uSteps.zw;\n"
            + "  vec3 s1 = texture2D(sCam, vCamUv - d1).rgb;\n"
            + "  vec3 s2 = texture2D(sCam, vCamUv + d1).rgb;\n"
            + "  vec3 s3 = texture2D(sCam, vCamUv - d2).rgb;\n"
            + "  vec3 s4 = texture2D(sCam, vCamUv + d2).rgb;\n"
            + "  vec3 s5 = texture2D(sCam, vCamUv - uSteps.xy).rgb;\n"
            + "  vec3 s6 = texture2D(sCam, vCamUv + uSteps.xy).rgb;\n"
            + "  vec3 s7 = texture2D(sCam, vCamUv - uSteps.zw).rgb;\n"
            + "  vec3 s8 = texture2D(sCam, vCamUv + uSteps.zw).rgb;\n"
            + "  if (isBL(c0.rgb) || isBL(s1) || isBL(s2) || isBL(s3) || isBL(s4)\n"
            + "      || isBL(s5) || isBL(s6) || isBL(s7) || isBL(s8)) discard;\n"
            + "  bool c0Rd = isRD(c0.rgb);\n"
            + "  bool rNb = isRD(s1) || isRD(s2) || isRD(s3) || isRD(s4)\n"
            + "      || isRD(s5) || isRD(s6) || isRD(s7) || isRD(s8);\n"
            + "  bool rAny = c0Rd || (rNb && !isNW(c0.rgb));\n"
            + "  bool rSolid = false;\n"
            + "  if (rAny) {\n"
            + "    vec2 rw1 = d1 * 2.4;\n"
            + "    vec2 rw2 = d2 * 2.4;\n"
            + "    float rCnt = 0.0;\n"
            + "    if (isRD(texture2D(sCam, vCamUv - rw1).rgb)) rCnt += 1.0;\n"
            + "    if (isRD(texture2D(sCam, vCamUv + rw1).rgb)) rCnt += 1.0;\n"
            + "    if (isRD(texture2D(sCam, vCamUv - rw2).rgb)) rCnt += 1.0;\n"
            + "    if (isRD(texture2D(sCam, vCamUv + rw2).rgb)) rCnt += 1.0;\n"
            + "    rSolid = (rCnt >= 3.0);\n"
            + "    if (!rSolid) discard;\n"
            + "  }\n"
            + "  bool yAny = isYL(c0.rgb) || isYL(s1) || isYL(s2) || isYL(s3) || isYL(s4)\n"
            + "      || isYL(s5) || isYL(s6) || isYL(s7) || isYL(s8);\n"
            + "  if (yAny) {\n"
            + "    vec2 w1 = d1 * 2.4;\n"
            + "    vec2 w2 = d2 * 2.4;\n"
            + "    bool ySolid = isYL(c0.rgb)\n"
            + "        && isYL(texture2D(sCam, vCamUv - w1).rgb)\n"
            + "        && isYL(texture2D(sCam, vCamUv + w1).rgb)\n"
            + "        && isYL(texture2D(sCam, vCamUv - w2).rgb)\n"
            + "        && isYL(texture2D(sCam, vCamUv + w2).rgb);\n"
            + "    if (!ySolid) discard;\n"
            + "  }\n"
            + "  if (max(c0.r, max(c0.g, c0.b)) < 0.36) {\n"
            + "    vec2 oX = uSteps.xy * 1.55;\n"
            + "    vec2 oY = uSteps.zw * 1.55;\n"
            + "    vec2 od1 = (oX + oY) * 0.72;\n"
            + "    vec2 od2 = (oX - oY) * 0.72;\n"
            + "    vec3 n1 = texture2D(sCam, vCamUv - oX).rgb;\n"
            + "    vec3 n2 = texture2D(sCam, vCamUv + oX).rgb;\n"
            + "    vec3 n3 = texture2D(sCam, vCamUv - oY).rgb;\n"
            + "    vec3 n4 = texture2D(sCam, vCamUv + oY).rgb;\n"
            + "    vec3 n5 = texture2D(sCam, vCamUv - od1).rgb;\n"
            + "    vec3 n6 = texture2D(sCam, vCamUv + od1).rgb;\n"
            + "    vec3 n7 = texture2D(sCam, vCamUv - od2).rgb;\n"
            + "    vec3 n8 = texture2D(sCam, vCamUv + od2).rgb;\n"
            + "    if (isBL(n1) || isBL(n2) || isBL(n3) || isBL(n4)\n"
            + "        || isBL(n5) || isBL(n6) || isBL(n7) || isBL(n8)\n"
            + "        || isYL(n1) || isYL(n2) || isYL(n3) || isYL(n4)\n"
            + "        || isYL(n5) || isYL(n6) || isYL(n7) || isYL(n8)) discard;\n"
            + "    if (!rSolid && (isRD(n1) || isRD(n2) || isRD(n3) || isRD(n4)\n"
            + "        || isRD(n5) || isRD(n6) || isRD(n7) || isRD(n8))) {\n"
            + "      vec2 rd1 = d1 * 2.4;\n"
            + "      vec2 rd2 = d2 * 2.4;\n"
            + "      float rnCnt = 0.0;\n"
            + "      if (isRD(texture2D(sCam, vCamUv - rd1).rgb)) rnCnt += 1.0;\n"
            + "      if (isRD(texture2D(sCam, vCamUv + rd1).rgb)) rnCnt += 1.0;\n"
            + "      if (isRD(texture2D(sCam, vCamUv - rd2).rgb)) rnCnt += 1.0;\n"
            + "      if (isRD(texture2D(sCam, vCamUv + rd2).rgb)) rnCnt += 1.0;\n"
            + "      if (rnCnt < 3.0) discard;\n"
            + "    }\n"
            + "  }\n"
            + "  float glareW = (c0.r > 0.94 && c0.g > 0.94 && c0.b > 0.94) ? 0.25 : 1.0;\n"
            + "  float alpha = vMeta.x * glareW;\n"
            + "  if (alpha < 0.02) discard;\n"
            + "  gl_FragColor = (uPremulOut > 0.5) ? vec4(c0.rgb * alpha, alpha) : vec4(c0.rgb, alpha);\n"
            + "}\n";

    private static final String VS_VAV_BG =
            "attribute vec2 aPos;\n"
            + "attribute vec2 aTex;\n"
            + "uniform vec4 uPoseBase;\n"   // wrappedBaseX, wrappedBaseY, cosPsi, sinPsi
            + "uniform float uWorldSize;\n"
            + "varying vec2 vWorldUv;\n"
            + "void main() {\n"
            + "  gl_Position = vec4(aPos, 0.0, 1.0);\n"
            + "  float xv = -3.8 + aTex.y * 9.0;\n"
            + "  float yv = 4.0 - aTex.x * 8.0;\n"
            + "  float wx = uPoseBase.x + uPoseBase.z * xv - uPoseBase.w * yv;\n"
            + "  float wy = uPoseBase.y + uPoseBase.w * xv + uPoseBase.z * yv;\n"
            + "  vWorldUv = vec2(wx, wy) / uWorldSize;\n"
            + "}\n";

    private static final String FS_VAV_BG =
            "precision mediump float;\n"
            + "uniform sampler2D sWorld;\n"
            + "varying vec2 vWorldUv;\n"
            + "void main() {\n"
            + "  vec4 wSample = texture2D(sWorld, vWorldUv);\n"
            + "  vec3 slate = vec3(0.078, 0.098, 0.133);\n"
            + "  vec3 floorCol = clamp(wSample.rgb / max(wSample.a, 0.035), 0.0, 1.0);\n"
            + "  float vis = smoothstep(0.03, 0.16, wSample.a);\n"
            + "  if (wSample.a < 0.22) {\n"
            + "    float r1 = 10.0 / 1024.0;\n"
            + "    vec4 sL = texture2D(sWorld, vWorldUv - vec2(r1, 0.0));\n"
            + "    vec4 sR = texture2D(sWorld, vWorldUv + vec2(r1, 0.0));\n"
            + "    vec4 sU = texture2D(sWorld, vWorldUv - vec2(0.0, r1));\n"
            + "    vec4 sD = texture2D(sWorld, vWorldUv + vec2(0.0, r1));\n"
            + "    float nearA = max(max(sL.a, sR.a), max(sU.a, sD.a));\n"
            + "    if (nearA >= 0.15) {\n"
            + "      vec3 fillC = vec3(0.0);\n"
            + "      float fillW = 0.0;\n"
            + "      if (sL.a > 0.20 && sR.a > 0.20) {\n"
            + "        float wt = min(sL.a, sR.a);\n"
            + "        fillC += 0.5 * (clamp(sL.rgb / sL.a, 0.0, 1.0) + clamp(sR.rgb / sR.a, 0.0, 1.0)) * wt;\n"
            + "        fillW += wt;\n"
            + "      }\n"
            + "      if (sU.a > 0.20 && sD.a > 0.20) {\n"
            + "        float wt = min(sU.a, sD.a);\n"
            + "        fillC += 0.5 * (clamp(sU.rgb / sU.a, 0.0, 1.0) + clamp(sD.rgb / sD.a, 0.0, 1.0)) * wt;\n"
            + "        fillW += wt;\n"
            + "      }\n"
            + "      float d1 = 7.5 / 1024.0;\n"
            + "      vec4 sA1 = texture2D(sWorld, vWorldUv - vec2(d1, d1));\n"
            + "      vec4 sB1 = texture2D(sWorld, vWorldUv + vec2(d1, d1));\n"
            + "      if (sA1.a > 0.20 && sB1.a > 0.20) {\n"
            + "        float wt = min(sA1.a, sB1.a);\n"
            + "        fillC += 0.5 * (clamp(sA1.rgb / sA1.a, 0.0, 1.0) + clamp(sB1.rgb / sB1.a, 0.0, 1.0)) * wt;\n"
            + "        fillW += wt;\n"
            + "      }\n"
            + "      vec4 sA2 = texture2D(sWorld, vWorldUv - vec2(d1, -d1));\n"
            + "      vec4 sB2 = texture2D(sWorld, vWorldUv + vec2(d1, -d1));\n"
            + "      if (sA2.a > 0.20 && sB2.a > 0.20) {\n"
            + "        float wt = min(sA2.a, sB2.a);\n"
            + "        fillC += 0.5 * (clamp(sA2.rgb / sA2.a, 0.0, 1.0) + clamp(sB2.rgb / sB2.a, 0.0, 1.0)) * wt;\n"
            + "        fillW += wt;\n"
            + "      }\n"
            + "      if (fillW < 0.01) {\n"
            + "        float r2 = 18.0 / 1024.0;\n"
            + "        vec4 sL2 = texture2D(sWorld, vWorldUv - vec2(r2, 0.0));\n"
            + "        vec4 sR2 = texture2D(sWorld, vWorldUv + vec2(r2, 0.0));\n"
            + "        if (sL2.a > 0.20 && sR2.a > 0.20) {\n"
            + "          float wt = min(sL2.a, sR2.a);\n"
            + "          fillC += 0.5 * (clamp(sL2.rgb / sL2.a, 0.0, 1.0) + clamp(sR2.rgb / sR2.a, 0.0, 1.0)) * wt;\n"
            + "          fillW += wt;\n"
            + "        }\n"
            + "        vec4 sU2 = texture2D(sWorld, vWorldUv - vec2(0.0, r2));\n"
            + "        vec4 sD2 = texture2D(sWorld, vWorldUv + vec2(0.0, r2));\n"
            + "        if (sU2.a > 0.20 && sD2.a > 0.20) {\n"
            + "          float wt = min(sU2.a, sD2.a);\n"
            + "          fillC += 0.5 * (clamp(sU2.rgb / sU2.a, 0.0, 1.0) + clamp(sD2.rgb / sD2.a, 0.0, 1.0)) * wt;\n"
            + "          fillW += wt;\n"
            + "        }\n"
            + "        float d2 = 13.5 / 1024.0;\n"
            + "        vec4 sP1 = texture2D(sWorld, vWorldUv - vec2(d2, d2));\n"
            + "        vec4 sQ1 = texture2D(sWorld, vWorldUv + vec2(d2, d2));\n"
            + "        if (sP1.a > 0.20 && sQ1.a > 0.20) {\n"
            + "          float wt = min(sP1.a, sQ1.a);\n"
            + "          fillC += 0.5 * (clamp(sP1.rgb / sP1.a, 0.0, 1.0) + clamp(sQ1.rgb / sQ1.a, 0.0, 1.0)) * wt;\n"
            + "          fillW += wt;\n"
            + "        }\n"
            + "        vec4 sP2 = texture2D(sWorld, vWorldUv - vec2(d2, -d2));\n"
            + "        vec4 sQ2 = texture2D(sWorld, vWorldUv + vec2(d2, -d2));\n"
            + "        if (sP2.a > 0.20 && sQ2.a > 0.20) {\n"
            + "          float wt = min(sP2.a, sQ2.a);\n"
            + "          fillC += 0.5 * (clamp(sP2.rgb / sP2.a, 0.0, 1.0) + clamp(sQ2.rgb / sQ2.a, 0.0, 1.0)) * wt;\n"
            + "          fillW += wt;\n"
            + "        }\n"
            + "      }\n"
            + "      if (fillW >= 0.01) {\n"
            + "        vec3 bridged = fillC / fillW;\n"
            + "        float origMix = smoothstep(0.03, 0.22, wSample.a);\n"
            + "        floorCol = mix(bridged, floorCol, origMix);\n"
            + "        vis = max(vis, smoothstep(0.18, 0.45, fillW));\n"
            + "      }\n"
            + "    }\n"
            + "  }\n"
            + "  gl_FragColor = vec4(mix(slate, floorCol, vis), 1.0);\n"
            + "}\n";

    private static final String VS_WEDGE =
            "attribute vec2 aPos;\n"
            + "attribute vec2 aCamUv;\n"
            + "attribute float aAlpha;\n"
            + "uniform mat4 uTexMatrix;\n"
            + "uniform float uCamX;\n"
            + "uniform vec2 uCamYawCS;\n"
            + "varying vec2 vCamUv;\n"
            + "varying float vAlpha;\n"
            + "void main() {\n"
            + "  float xv = -3.8 + 0.5 * (aPos.y + 1.0) * 9.0;\n"
            + "  float yv = -aPos.x * 4.0;\n"
            + "  float rx = xv - uCamX;\n"
            + "  float vx = uCamX + uCamYawCS.x * rx - uCamYawCS.y * yv;\n"
            + "  float vy = uCamYawCS.y * rx + uCamYawCS.x * yv;\n"
            + "  float outX = -vy / 4.0;\n"
            + "  float outY = 2.0 * ((vx + 3.8) / 9.0) - 1.0;\n"
            + "  gl_Position = vec4(outX, outY, 0.0, 1.0);\n"
            + "  vCamUv = (uTexMatrix * vec4(aCamUv, 0.0, 1.0)).xy;\n"
            + "  vAlpha = aAlpha;\n"
            + "}\n";

    private static final String FS_WEDGE =
            "#extension GL_OES_EGL_image_external : require\n"
            + "precision mediump float;\n"
            + "uniform samplerExternalOES sCam;\n"
            + "uniform vec4 uSteps;\n"
            + "uniform float uInpaint;\n"
            + "varying vec2 vCamUv;\n"
            + "varying float vAlpha;\n"
            + "bool isBL(vec3 c) {\n"
            + "  return (c.b > 0.30) && ((c.b - c.r) > 0.13) && ((c.b - c.g) > 0.08);\n"
            + "}\n"
            + "bool isRD(vec3 c) {\n"
            + "  return (c.r > 0.44) && (c.g < 0.46) && (c.b < 0.52) && ((c.r - c.g) > 0.19) && ((c.r - c.b) > 0.18) && ((c.g - c.b) < 0.10);\n"
            + "}\n"
            + "bool isNW(vec3 c) {\n"
            + "  float mx = max(c.r, max(c.g, c.b));\n"
            + "  float mn = min(c.r, min(c.g, c.b));\n"
            + "  return (mn > 0.42) && ((mx - mn) < 0.18);\n"
            + "}\n"
            + "bool isYL(vec3 c) {\n"
            + "  float rg = c.r - c.g;\n"
            + "  float gb = c.g - c.b;\n"
            + "  float rb = c.r - c.b;\n"
            + "  bool warmSat = (rg < 0.16) || ((rg < 0.22) && (gb > 0.26) && (rb > 0.42));\n"
            + "  return (c.r > 0.45) && (c.g > 0.34) && (gb > 0.20) && (rb > 0.26) && ((c.g - c.r) < 0.08) && warmSat;\n"
            + "}\n"
            + "void main() {\n"
            + "  if (vAlpha < 0.01) discard;\n"
            + "  vec4 liveC = texture2D(sCam, vCamUv);\n"
            + "  vec2 d1 = uSteps.xy + uSteps.zw;\n"
            + "  vec2 d2 = uSteps.xy - uSteps.zw;\n"
            + "  vec3 s1 = texture2D(sCam, vCamUv - d1).rgb;\n"
            + "  vec3 s2 = texture2D(sCam, vCamUv + d1).rgb;\n"
            + "  vec3 s3 = texture2D(sCam, vCamUv - d2).rgb;\n"
            + "  vec3 s4 = texture2D(sCam, vCamUv + d2).rgb;\n"
            + "  vec3 s5 = texture2D(sCam, vCamUv - uSteps.xy).rgb;\n"
            + "  vec3 s6 = texture2D(sCam, vCamUv + uSteps.xy).rgb;\n"
            + "  vec3 s7 = texture2D(sCam, vCamUv - uSteps.zw).rgb;\n"
            + "  vec3 s8 = texture2D(sCam, vCamUv + uSteps.zw).rgb;\n"
            + "  bool isPgs = isBL(liveC.rgb) || isBL(s1) || isBL(s2) || isBL(s3) || isBL(s4)\n"
            + "      || isBL(s5) || isBL(s6) || isBL(s7) || isBL(s8);\n"
            + "  if (!isPgs) {\n"
            + "    bool c0Rd = isRD(liveC.rgb);\n"
            + "    bool rNb = isRD(s1) || isRD(s2) || isRD(s3) || isRD(s4)\n"
            + "        || isRD(s5) || isRD(s6) || isRD(s7) || isRD(s8);\n"
            + "    bool rAny = c0Rd || (rNb && !isNW(liveC.rgb));\n"
            + "    if (rAny) {\n"
            + "      vec2 rw1 = d1 * 2.4;\n"
            + "      vec2 rw2 = d2 * 2.4;\n"
            + "      float rCnt = 0.0;\n"
            + "      if (isRD(texture2D(sCam, vCamUv - rw1).rgb)) rCnt += 1.0;\n"
            + "      if (isRD(texture2D(sCam, vCamUv + rw1).rgb)) rCnt += 1.0;\n"
            + "      if (isRD(texture2D(sCam, vCamUv - rw2).rgb)) rCnt += 1.0;\n"
            + "      if (isRD(texture2D(sCam, vCamUv + rw2).rgb)) rCnt += 1.0;\n"
            + "      if (rCnt < 3.0) isPgs = true;\n"
            + "    }\n"
            + "  }\n"
            + "  if (!isPgs) {\n"
            + "    bool yAny = isYL(liveC.rgb) || isYL(s1) || isYL(s2) || isYL(s3) || isYL(s4)\n"
            + "        || isYL(s5) || isYL(s6) || isYL(s7) || isYL(s8);\n"
            + "    if (yAny) {\n"
            + "      vec2 w1 = d1 * 2.4;\n"
            + "      vec2 w2 = d2 * 2.4;\n"
            + "      bool ySolid = isYL(liveC.rgb)\n"
            + "          && isYL(texture2D(sCam, vCamUv - w1).rgb)\n"
            + "          && isYL(texture2D(sCam, vCamUv + w1).rgb)\n"
            + "          && isYL(texture2D(sCam, vCamUv - w2).rgb)\n"
            + "          && isYL(texture2D(sCam, vCamUv + w2).rgb);\n"
            + "      if (!ySolid) isPgs = true;\n"
            + "    }\n"
            + "  }\n"
            + "  if (isPgs) {\n"
            + "    if (uInpaint < 0.5) discard;\n"
            + "    vec3 accB = vec3(0.0);\n"
            + "    vec3 accA = vec3(0.0);\n"
            + "    float cntB = 0.0;\n"
            + "    float cntA = 0.0;\n"
            + "    vec2 o1 = uSteps.xy * 2.5;\n"
            + "    vec2 o2 = uSteps.zw * 2.5;\n"
            + "    vec3 n1 = texture2D(sCam, vCamUv - o1).rgb;\n"
            + "    vec3 n2 = texture2D(sCam, vCamUv + o1).rgb;\n"
            + "    vec3 n3 = texture2D(sCam, vCamUv - o2).rgb;\n"
            + "    vec3 n4 = texture2D(sCam, vCamUv + o2).rgb;\n"
            + "    if (!isBL(n1) && !isRD(n1) && !isYL(n1)) { accA += n1; cntA += 1.0; if (max(n1.r, max(n1.g, n1.b)) >= 0.24) { accB += n1; cntB += 1.0; } }\n"
            + "    if (!isBL(n2) && !isRD(n2) && !isYL(n2)) { accA += n2; cntA += 1.0; if (max(n2.r, max(n2.g, n2.b)) >= 0.24) { accB += n2; cntB += 1.0; } }\n"
            + "    if (!isBL(n3) && !isRD(n3) && !isYL(n3)) { accA += n3; cntA += 1.0; if (max(n3.r, max(n3.g, n3.b)) >= 0.24) { accB += n3; cntB += 1.0; } }\n"
            + "    if (!isBL(n4) && !isRD(n4) && !isYL(n4)) { accA += n4; cntA += 1.0; if (max(n4.r, max(n4.g, n4.b)) >= 0.24) { accB += n4; cntB += 1.0; } }\n"
            + "    if (cntB >= 0.5) liveC.rgb = accB / cntB;\n"
            + "    else if (cntA >= 0.5) liveC.rgb = accA / cntA;\n"
            + "    else discard;\n"
            + "  }\n"
            + "  gl_FragColor = vec4(liveC.rgb, vAlpha);\n"
            + "}\n";

    private static final String VS_SPRITE =
            "attribute vec2 aPos;\n"
            + "attribute vec2 aTex;\n"
            + "varying vec2 vTex;\n"
            + "void main() {\n"
            + "  gl_Position = vec4(aPos, 0.0, 1.0);\n"
            + "  vTex = aTex;\n"
            + "}\n";

    private static final String FS_SPRITE =
            "precision mediump float;\n"
            + "uniform sampler2D sTex;\n"
            + "varying vec2 vTex;\n"
            + "void main() {\n"
            + "  gl_FragColor = texture2D(sTex, vTex);\n"
            + "}\n";

    private static final String VS_COLOR =
            "attribute vec2 aPos;\n"
            + "void main() {\n"
            + "  gl_Position = vec4(aPos, 0.0, 1.0);\n"
            + "}\n";

    private static final String FS_COLOR =
            "precision mediump float;\n"
            + "uniform vec4 uColor;\n"
            + "void main() {\n"
            + "  gl_FragColor = uColor;\n"
            + "}\n";

    private static final float[] FULL_QUAD = {
            -1f, -1f, 0f, 0f,
             1f, -1f, 1f, 0f,
            -1f,  1f, 0f, 1f,
             1f,  1f, 1f, 1f
    };

    private static final float[] CAR_SHADOW_QUAD;
    private static final float[] CAR_SPRITE_QUAD;
    static {
        float ndcLeft = -(float) (VavCalibration.WIDTH_MIRRORS_M * 0.5) / VAV_Y_HALF;
        float ndcRight = -ndcLeft;
        float ndcRear = 2.0f * ((-(float) VavCalibration.REAR_OVERHANG_M - VAV_X_MIN) / (VAV_X_MAX - VAV_X_MIN)) - 1.0f;
        float ndcFront = 2.0f * (((float) (VavCalibration.WHEELBASE_M + VavCalibration.FRONT_OVERHANG_M) - VAV_X_MIN) / (VAV_X_MAX - VAV_X_MIN)) - 1.0f;

        CAR_SPRITE_QUAD = new float[] {
                ndcLeft,  ndcRear,  0f, 1f,
                ndcRight, ndcRear,  1f, 1f,
                ndcLeft,  ndcFront, 0f, 0f,
                ndcRight, ndcFront, 1f, 0f
        };
        float sxOff = 0.030f;
        float syOff = -0.025f;
        CAR_SHADOW_QUAD = new float[] {
                ndcLeft - 0.02f + sxOff,  ndcRear - 0.015f + syOff,  0f, 1f,
                ndcRight + 0.02f + sxOff, ndcRear - 0.015f + syOff,  1f, 1f,
                ndcLeft - 0.02f + sxOff,  ndcFront + 0.015f + syOff, 0f, 0f,
                ndcRight + 0.02f + sxOff, ndcFront + 0.015f + syOff, 1f, 0f
        };
    }

    private volatile Context ctx;
    private volatile OdometryTracker odometry;
    private volatile ProbeSession session;
    private volatile Callbacks callbacks;
    private final FramePacer pacer = new FramePacer();

    private volatile SurfaceTexture surfaceTexture;
    private volatile boolean hasEverReceivedFrame;
    private volatile boolean hasLatchedFrame;
    private volatile boolean resetPending;
    private long latchedStTsNs;

    private final float[] texMat = new float[16];
    private final OdometryTracker.Pose poseBuf = new OdometryTracker.Pose();
    private final float[] arcVerts = new float[22 * 4];
    private final float[] scaleBarVerts = new float[12];
    private final RectF hudBgRect = new RectF();
    private final float[] hudQuadVerts = new float[16];
    private final float[] titleQuadVerts = new float[16];
    private final float[] recBadgeQuadVerts = new float[16];
    private final float[] recHudQuadVerts = new float[16];
    private final float[] recTitleQuadVerts = new float[16];
    private final float[] cornerXv = new float[4];
    private final float[] cornerYv = new float[4];

    private VavMesh mesh;
    private int uploadedPitchKey = Integer.MIN_VALUE;
    private VehicleProfile uploadedMeshProfile;
    private VehicleProfile uploadedCarProfile;
    private FloatBuffer fullQuadBuf;
    private FloatBuffer spriteQuadBuf;
    private FloatBuffer shadowQuadBuf;
    private FloatBuffer fuseVertBuf;
    private ShortBuffer fuseIdxBuf;
    private FloatBuffer wedgeVertBuf;
    private ShortBuffer wedgeIdxBuf;
    private FloatBuffer gridBuf;
    private FloatBuffer arcBuf;
    private FloatBuffer hudQuadBuf;
    private FloatBuffer titleQuadBuf;
    private FloatBuffer recBadgeQuadBuf;
    private FloatBuffer recHudQuadBuf;
    private FloatBuffer recTitleQuadBuf;
    private ByteBuffer sanityBuf;

    private int progLive;
    private int liveAPos, liveATex, liveUMat, liveUCrop, liveUSCam;

    private int progFuse;
    private int fuseAVeh, fuseACamUv, fuseAMeta, fuseUPoseBase, fuseUCamX, fuseUCamYawCS, fuseUWorldSize, fuseUTileOff, fuseUTexMat, fuseUDepthBias, fuseUSCam, fuseUSteps, fuseUPremulOut;

    private int progVavBg;
    private int bgAPos, bgATex, bgUPoseBase, bgUWorldSize, bgUSWorld;

    private int progWedge;
    private int wdgAPos, wdgACamUv, wdgAAlpha, wdgUTexMat, wdgUCamX, wdgUCamYawCS, wdgUSCam, wdgUSteps, wdgUInpaint;

    private int progSprite;
    private int sprAPos, sprATex, sprUSTex;

    private int progColor;
    private int colAPos, colUColor;

    private int oesTexId;
    private int fboWorldId;
    private int texWorldId;
    private int rboWorldDepthId;
    private boolean hasWorldDepth;
    private int recFboId;
    private int recFboTexId;
    private int recFboW;
    private int recFboH;
    private int texCarId;
    private int texShadowId;
    private int texTitleId;
    private final int[] texHudIds = new int[2];
    private int activeHudSlot;
    private final int[] texRecIds = new int[2];
    private int activeRecSlot;

    private Bitmap hudBmp;
    private Canvas hudCanvas;
    private Paint hudBgPaint;
    private Paint hudTextPaint;
    private String lastHudText = "";
    private boolean lastHudWarn;
    private long lastHudUploadMs;

    private Bitmap recBmp;
    private Canvas recCanvas;
    private Paint recBgPaint;
    private Paint recStrokePaint;
    private Paint recDotPaint;
    private Paint recTextPaint;
    private final RectF recBgRect = new RectF();
    private int lastRecState = -1;
    private long lastRecSec = -1L;
    private boolean recBadgeVisible;

    private int viewW = 1780;
    private int viewH = 720;
    private int cachedHudLiveW = -1;
    private int cachedTitleVavW = -1;
    private int cachedLayoutViewH = -1;
    private int cachedRecLiveW = -1;
    private int cachedRecVavW = -1;
    private int cachedRecOutH = -1;

    private int lastMinCx = Integer.MIN_VALUE;
    private int lastMaxCx;
    private int lastMinCy;
    private int lastMaxCy;

    private boolean hasFusedOnce;
    private long lastFuseMs;
    private double lastFusedX;
    private double lastFusedY;
    private double lastFusedPsi;
    private int lastObservedRevCount;
    private int postReversalSkipFrames;
    private boolean clearedForCanIncompat;

    private long frameCount;
    private int fusedKeyframes;
    private long fpsWindowStartMs;
    private int fpsWindowFrames;
    private float measuredFps;
    private boolean sanityChecked;
    private boolean texMatLogged;

    static boolean isOemCarCached() {
        return cachedIsOemCar;
    }

    static void ensureStaticAssets(Context ctx) {
        synchronized (ASSET_LOCK) {
            if (assetsReady && cachedCarBmp != null && !cachedCarBmp.isRecycled()
                    && cachedShadowBmp != null && !cachedShadowBmp.isRecycled()
                    && cachedTitleBmp != null && !cachedTitleBmp.isRecycled()) {
                return;
            }
            Bitmap car = (ctx != null) ? loadOemCarBitmap(ctx) : null;
            if (car != null) {
                cachedIsOemCar = true;
            } else {
                car = buildProceduralCarBitmap();
                cachedIsOemCar = false;
            }
            cachedCarBmp = car;
            cachedShadowBmp = buildShadowBitmap(car);
            cachedTitleBmp = buildTitleBadgeBitmap();
            assetsReady = true;
        }
    }

    public VavGlRenderer() {
        Matrix.setIdentityM(texMat, 0);
    }

    public Context appContext() {
        return ctx;
    }

    public ProbeSession currentSession() {
        return session;
    }

    public boolean hasEverReceivedFrame() {
        return hasEverReceivedFrame;
    }

    public SurfaceTexture surfaceTexture() {
        return surfaceTexture;
    }

    public int markFrameArrived() {
        return pacer.markArrival();
    }

    public int pendingFrameCount() {
        return pacer.pendingCount();
    }

    public boolean hasLatchedFrame() {
        return hasLatchedFrame;
    }

    public long frameCount() {
        return frameCount;
    }

    public void resetPacer() {
        hasLatchedFrame = false;
        pacer.reset();
    }

    public void bindSession(Context appCtx, OdometryTracker odom, ProbeSession sess, Callbacks cb) {
        if (appCtx != null) {
            this.ctx = appCtx;
        }
        this.odometry = odom;
        this.session = sess;
        this.callbacks = cb;
        this.surfaceTexture = null;
        this.hasEverReceivedFrame = false;
        this.hasLatchedFrame = false;
        this.latchedStTsNs = 0L;
        this.resetPending = true;
        this.lastMinCx = Integer.MIN_VALUE;
        this.hasFusedOnce = false;
        this.lastFuseMs = 0L;
        this.lastFusedX = 0.0;
        this.lastFusedY = 0.0;
        this.lastFusedPsi = 0.0;
        this.lastObservedRevCount = 0;
        this.postReversalSkipFrames = 0;
        this.clearedForCanIncompat = false;
        this.frameCount = 0L;
        this.fusedKeyframes = 0;
        this.fpsWindowStartMs = SystemClock.uptimeMillis();
        this.fpsWindowFrames = 0;
        this.measuredFps = 0f;
        this.sanityChecked = false;
        this.texMatLogged = false;
        this.lastHudText = "";
        this.lastHudWarn = false;
        this.lastHudUploadMs = 0L;
        this.lastRecState = -1;
        this.lastRecSec = -1L;
        this.recBadgeVisible = false;
        this.pacer.reset();
        Matrix.setIdentityM(this.texMat, 0);
    }

    public void unbindSession() {
        this.odometry = null;
        this.session = null;
        this.callbacks = null;
        this.hasLatchedFrame = false;
        this.hasEverReceivedFrame = false;
    }

    public void onGlContextLost() {
        this.surfaceTexture = null;
        this.oesTexId = 0;
        this.fboWorldId = 0;
        this.texWorldId = 0;
        this.rboWorldDepthId = 0;
        this.hasWorldDepth = false;
        this.recFboId = 0;
        this.recFboTexId = 0;
        this.recFboW = 0;
        this.recFboH = 0;
        this.texCarId = 0;
        this.texShadowId = 0;
        this.texTitleId = 0;
        this.texHudIds[0] = 0;
        this.texHudIds[1] = 0;
        this.activeHudSlot = 0;
        this.texRecIds[0] = 0;
        this.texRecIds[1] = 0;
        this.activeRecSlot = 0;
        this.lastRecState = -1;
        this.lastRecSec = -1L;
        this.recBadgeVisible = false;
        this.resetPending = true;
        this.hasLatchedFrame = false;
        this.uploadedPitchKey = Integer.MIN_VALUE;
        this.uploadedMeshProfile = null;
        this.uploadedCarProfile = null;
    }

    public void notifySurfaceTextureReady(SurfaceTexture st) {
        Callbacks cb = this.callbacks;
        if (cb != null && st != null) {
            cb.onSurfaceTextureReady(st);
        }
    }

    public void notifyGlError(String detail) {
        Callbacks cb = this.callbacks;
        if (cb != null) {
            cb.onGlError(detail);
        }
    }

    public void onViewportChanged(int width, int height) {
        if (width > 0) viewW = width;
        if (height > 0) viewH = height;
    }

    private void ensureMeshForProfileAndPitch(VehicleProfile vp, double pitchOffsetDeg) {
        if (vp == null) vp = VehicleProfile.NIRO_EV;
        double clamped = Math.max(-4.0, Math.min(4.0, pitchOffsetDeg));
        int key = (int) Math.round(clamped * 10.0);
        if (mesh != null && uploadedMeshProfile != null && uploadedMeshProfile.sameGeometryAs(vp)
                && key == uploadedPitchKey && fuseVertBuf != null && wedgeVertBuf != null) {
            return;
        }
        boolean changed = (uploadedPitchKey != Integer.MIN_VALUE
                && (key != uploadedPitchKey || uploadedMeshProfile == null || !uploadedMeshProfile.sameGeometryAs(vp)));
        mesh = VavMesh.forProfileAndPitch(vp, key / 10.0);
        cornerXv[0] = mesh.fuse.minXv; cornerYv[0] = mesh.fuse.minYv;
        cornerXv[1] = mesh.fuse.maxXv; cornerYv[1] = mesh.fuse.minYv;
        cornerXv[2] = mesh.fuse.minXv; cornerYv[2] = mesh.fuse.maxYv;
        cornerXv[3] = mesh.fuse.maxXv; cornerYv[3] = mesh.fuse.maxYv;
        fuseVertBuf = makeFloatBuffer(mesh.fuse.vertices);
        fuseIdxBuf = makeShortBuffer(mesh.fuse.indices);
        wedgeVertBuf = makeFloatBuffer(mesh.wedge.vertices);
        wedgeIdxBuf = makeShortBuffer(mesh.wedge.indices);
        if (gridBuf == null) {
            gridBuf = makeFloatBuffer(mesh.gridLines);
        }
        uploadedMeshProfile = vp;
        uploadedPitchKey = key;
        if (changed) {
            lastMinCx = Integer.MIN_VALUE;
            hasFusedOnce = false;
        }
    }

    private void ensureCarQuads(VehicleProfile vp) {
        if (vp == null) vp = VehicleProfile.NIRO_EV;
        if (uploadedCarProfile != null && uploadedCarProfile.sameGeometryAs(vp)
                && spriteQuadBuf != null && shadowQuadBuf != null) {
            return;
        }
        uploadedCarProfile = vp;
        float ndcLeft = -(float) (vp.widthMirrorsM * 0.5) / VAV_Y_HALF;
        float ndcRight = -ndcLeft;
        float ndcRear = 2.0f * ((-(float) vp.rearOverhangM - VAV_X_MIN) / (VAV_X_MAX - VAV_X_MIN)) - 1.0f;
        float ndcFront = 2.0f * (((float) (vp.wheelbaseM + vp.frontOverhangM) - VAV_X_MIN) / (VAV_X_MAX - VAV_X_MIN)) - 1.0f;

        float[] sp = new float[] {
                ndcLeft,  ndcRear,  0f, 1f,
                ndcRight, ndcRear,  1f, 1f,
                ndcLeft,  ndcFront, 0f, 0f,
                ndcRight, ndcFront, 1f, 0f
        };
        float sxOff = 0.030f;
        float syOff = -0.025f;
        float[] sh = new float[] {
                ndcLeft - 0.02f + sxOff,  ndcRear - 0.015f + syOff,  0f, 1f,
                ndcRight + 0.02f + sxOff, ndcRear - 0.015f + syOff,  1f, 1f,
                ndcLeft - 0.02f + sxOff,  ndcFront + 0.015f + syOff, 0f, 0f,
                ndcRight + 0.02f + sxOff, ndcFront + 0.015f + syOff, 1f, 0f
        };
        if (spriteQuadBuf == null) {
            spriteQuadBuf = makeFloatBuffer(sp);
        } else {
            spriteQuadBuf.position(0);
            spriteQuadBuf.put(sp).position(0);
        }
        if (shadowQuadBuf == null) {
            shadowQuadBuf = makeFloatBuffer(sh);
        } else {
            shadowQuadBuf.position(0);
            shadowQuadBuf.put(sh).position(0);
        }
    }

    public void initGlResourcesOnGlThread(Context appCtx, ProbeSession sess) {
        Context effectiveCtx = (appCtx != null) ? appCtx : this.ctx;
        VehicleProfile initVp = (sess != null) ? sess.config().vehicleProfile : SystemInspector.detectVehicleProfile();
        ensureMeshForProfileAndPitch(initVp, sess != null ? sess.config().pitchOffsetDeg : VavCalibration.DEFAULT_PITCH_OFFSET_DEG);
        ensureCarQuads(initVp);

        fullQuadBuf = makeFloatBuffer(FULL_QUAD);
        arcBuf = makeFloatBuffer(arcVerts);
        hudQuadBuf = makeFloatBuffer(hudQuadVerts);
        titleQuadBuf = makeFloatBuffer(titleQuadVerts);
        recBadgeQuadBuf = makeFloatBuffer(recBadgeQuadVerts);
        recHudQuadBuf = makeFloatBuffer(recHudQuadVerts);
        recTitleQuadBuf = makeFloatBuffer(recTitleQuadVerts);
        sanityBuf = ByteBuffer.allocateDirect(4 * 4 * 4).order(ByteOrder.nativeOrder());

        compilePrograms();
        createWorldFbo();
        createCarAndBadgeTextures(effectiveCtx, sess);
    }

    public SurfaceTexture createSessionSurfaceTextureOnGlThread(Handler cbHandler, boolean reusedGl) {
        if (oesTexId != 0) {
            GLES20.glDeleteTextures(1, new int[]{ oesTexId }, 0);
            oesTexId = 0;
        }
        createOesTexture();
        SurfaceTexture st = createSurfaceTexture(oesTexId, cbHandler);
        this.surfaceTexture = st;
        ProbeSession sess = this.session;
        if (sess != null) {
            sess.addEvent(String.format(Locale.US,
                    "vav_gl_init reused=%s renderer=%s ver=%s fbo=%dx%d depth=%s fuseIdx=%d wedgeIdx=%d car=%s",
                    reusedGl,
                    GLES20.glGetString(GLES20.GL_RENDERER),
                    GLES20.glGetString(GLES20.GL_VERSION),
                    FBO_SIZE, FBO_SIZE, hasWorldDepth, mesh.fuse.indexCount, mesh.wedge.indexCount,
                    cachedIsOemCar ? "oem" : "procedural"));
        }
        return st;
    }

    public void releaseSessionSurfaceTexture() {
        SurfaceTexture st = this.surfaceTexture;
        this.surfaceTexture = null;
        this.hasLatchedFrame = false;
        if (st != null) {
            try { st.setOnFrameAvailableListener(null); } catch (Throwable ignored) {}
            try { st.release(); } catch (Throwable ignored) {}
        }
        if (oesTexId != 0) {
            try { GLES20.glDeleteTextures(1, new int[]{ oesTexId }, 0); } catch (Throwable ignored) {}
            oesTexId = 0;
        }
    }

    /**
     * Drains incoming camera frames on the pre-window Pbuffer surface before the overlay SurfaceView
     * attaches, keeping BufferQueue maxQueue=1 free and keeping the latest frame latched.
     */
    public void drainPreWindowFrameOnGlThread() {
        SurfaceTexture st = this.surfaceTexture;
        if (st == null || pacer.pendingCount() <= 0) {
            return;
        }
        boolean drainedAny = false;
        for (int i = 0; i < 4 && pacer.pendingCount() > 0; i++) {
            pacer.takePending();
            pacer.recordDrainOnly();
            try {
                st.updateTexImage();
                st.getTransformMatrix(texMat);
                latchedStTsNs = st.getTimestamp();
                hasEverReceivedFrame = true;
                hasLatchedFrame = true;
                drainedAny = true;
            } catch (Throwable ignored) {
                break;
            }
        }
        if (drainedAny) {
            GLES20.glFlush();
        }
    }

    public void resetPacerForVisibleStart() {
        long anchor = (latchedStTsNs > 0L) ? latchedStTsNs : System.nanoTime();
        pacer.anchorTimestamp(anchor);
    }

    /**
     * Runs on engine GL thread with EGL current. Drains SurfaceTexture immediately on every arrival
     * so maxQueue=1 never stalls, and latches only 30fps same-parity frames for full rendering.
     */
    public boolean consumeQueuedFrameOnGlThread() {
        SurfaceTexture st = this.surfaceTexture;
        if (st == null || hasLatchedFrame || pacer.pendingCount() <= 0) {
            return false;
        }
        pacer.takePending();
        long stTsNs;
        try {
            st.updateTexImage();
            st.getTransformMatrix(texMat);
            stTsNs = st.getTimestamp();
        } catch (Throwable ignored) {
            return false;
        }
        hasEverReceivedFrame = true;
        long wallNowNs = System.nanoTime();
        long paceTs = (stTsNs > 0L) ? stTsNs : wallNowNs;
        if (pacer.shouldRenderTimestamp(paceTs, wallNowNs)) {
            latchedStTsNs = stTsNs;
            hasLatchedFrame = true;
            return true;
        }
        return false;
    }

    public String pacerStatsEvent(String cbThread) {
        return "vav_p2_pacer drained=" + pacer.drainedFrames()
                + " skips=" + pacer.pacedSkips()
                + " parityResyncs=" + pacer.parityResyncs()
                + " stCb=" + cbThread;
    }

    public void requestResetMosaic() {
        resetPending = true;
    }

    public void drawBackdropOnlyOnGlThread() {
        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, 0);
        GLES20.glDisable(GLES20.GL_SCISSOR_TEST);
        GLES20.glViewport(0, 0, viewW, viewH);
        GLES20.glClearColor(0.06f, 0.08f, 0.11f, 1.0f);
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT);
    }

    public boolean drawLatchedFrameOnGlThread() {
        SurfaceTexture st = this.surfaceTexture;
        if (st == null) return false;

        long drawStartNs = System.nanoTime();
        ProbeSession sess = this.session;
        VehicleProfile activeVp = (sess != null) ? sess.config().vehicleProfile : VehicleProfile.NIRO_EV;
        ensureMeshForProfileAndPitch(activeVp, sess != null ? sess.config().pitchOffsetDeg : VavCalibration.DEFAULT_PITCH_OFFSET_DEG);
        ensureCarQuads(activeVp);
        OdometryTracker odom = this.odometry;
        PerfMetrics perf = (sess != null) ? sess.perf() : null;

        if (resetPending) {
            resetPending = false;
            lastMinCx = Integer.MIN_VALUE;
            hasFusedOnce = false;
            lastFuseMs = 0L;
            clearedForCanIncompat = false;
        }

        boolean didFuse = false;
        boolean consumedLatched = false;
        if (hasLatchedFrame) {
            hasLatchedFrame = false;
            consumedLatched = true;
            long stTsNs = latchedStTsNs;

            long nowMs = SystemClock.uptimeMillis();
            long nowNs = System.nanoTime();
            long elNs = (Build.VERSION.SDK_INT >= 17) ? SystemClock.elapsedRealtimeNanos() : 0L;
            if (perf != null) {
                perf.onSurfaceTextureTimestamp(stTsNs, nowMs * 1000000L, nowNs, elNs);
                perf.onRenderFrameStart(nowMs, nowNs);
            }
            if (!texMatLogged && sess != null) {
                texMatLogged = true;
                sess.addEvent(String.format(Locale.US,
                        "vav_gl_texmat m=[%.3f,%.3f,%.3f,%.3f | %.3f,%.3f,%.3f,%.3f]",
                        texMat[0], texMat[1], texMat[4], texMat[5],
                        texMat[12], texMat[13], texMat[10], texMat[14]));
            }

            frameCount++;
            fpsWindowFrames++;
            long dtFps = nowMs - fpsWindowStartMs;
            if (dtFps >= 1000L) {
                measuredFps = (fpsWindowFrames * 1000.0f) / dtFps;
                fpsWindowFrames = 0;
                fpsWindowStartMs = nowMs;
            }

            int latencyMs = sess != null ? sess.config().cameraLatencyMs : 60;
            long stMs = stTsNs / 1000000L;
            long frameTsMs = (stTsNs > 0L && Math.abs(nowMs - stMs) < 500L) ? stMs : nowMs;
            if (odom != null) {
                odom.poseAt(frameTsMs - latencyMs, poseBuf);
            }

            if (poseBuf.reversalCount != lastObservedRevCount) {
                lastObservedRevCount = poseBuf.reversalCount;
                postReversalSkipFrames = POST_REVERSAL_SKIP_FRAMES;
            }

            boolean doFuse = false;
            if (poseBuf.canIncompatible) {
                if (!clearedForCanIncompat) {
                    GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, fboWorldId);
                    GLES20.glDisable(GLES20.GL_SCISSOR_TEST);
                    GLES20.glDisable(GLES20.GL_DEPTH_TEST);
                    GLES20.glClearColor(0f, 0f, 0f, 0f);
                    if (hasWorldDepth) {
                        GLES20.glDepthMask(true);
                        GLES20.glClearDepthf(1.0f);
                        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
                    } else {
                        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT);
                    }
                    GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, 0);
                    lastMinCx = Integer.MIN_VALUE;
                    hasFusedOnce = false;
                    clearedForCanIncompat = true;
                }
            } else {
                clearedForCanIncompat = false;
                if (!hasFusedOnce) {
                    doFuse = true;
                } else if (poseBuf.directionUncertain) {
                    // Pause world FBO painting during rolling D<->R shifts so uncertain heading/sign frames never burn double lines
                } else if (postReversalSkipFrames > 0) {
                    postReversalSkipFrames--;
                } else if (poseBuf.speedKph < 0.20) {
                    // Do not paint dead-stopped keyframes while turning steering wheel / shifting gears
                } else if (nowMs - lastFuseMs >= MIN_FUSE_INTERVAL_MS) {
                    double dMove = Math.hypot(poseBuf.x - lastFusedX, poseBuf.y - lastFusedY);
                    double dYawDeg = Math.abs(Math.toDegrees(poseBuf.psi - lastFusedPsi));
                    if (dMove >= 0.09 || dYawDeg >= 1.5) {
                        doFuse = true;
                    }
                }
            }
            if (doFuse) {
                updateWorldFbo(poseBuf);
                hasFusedOnce = true;
                lastFuseMs = nowMs;
                lastFusedX = poseBuf.x;
                lastFusedY = poseBuf.y;
                lastFusedPsi = poseBuf.psi;
                fusedKeyframes++;
                didFuse = true;
            }

            if (sess != null) {
                sess.onLiveGlFrame(frameCount, fusedKeyframes, measuredFps);
            }
        } else {
            long nowMs = SystemClock.uptimeMillis();
            int latencyMs = sess != null ? sess.config().cameraLatencyMs : 60;
            if (odom != null) {
                odom.poseAt(nowMs - latencyMs, poseBuf);
            }
        }

        if (!hasEverReceivedFrame) {
            drawBackdropOnlyOnGlThread();
            return false;
        }

        renderSplitDisplay(poseBuf, didFuse, viewW, viewH, false, 0);

        if (consumedLatched && perf != null) {
            perf.onDrawFrameEnd((System.nanoTime() - drawStartNs) / 1000L, didFuse);
        }

        Callbacks cb = this.callbacks;
        if (frameCount == 30L && cb != null) {
            cb.onFrame30Reached();
        }
        if (!sanityChecked && frameCount >= 5L) {
            sanityChecked = true;
            checkFrameSanity();
        }
        return didFuse;
    }

    public boolean drawEncoderFrameToFbo(int outW, int outH) {
        if (!hasEverReceivedFrame || surfaceTexture == null || outW <= 0 || outH <= 0) {
            return false;
        }
        if (!ensureRecFbo(outW, outH)) {
            return false;
        }
        renderSplitDisplay(poseBuf, true, outW, outH, true, recFboId);
        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, 0);
        GLES20.glFlush();
        return true;
    }

    public boolean readbackEncoderFbo(int outW, int outH, ByteBuffer dstRgba) {
        if (recFboId == 0 || recFboW != outW || recFboH != outH || dstRgba == null) {
            return false;
        }
        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, recFboId);
        dstRgba.position(0);
        GLES20.glReadPixels(0, 0, outW, outH, GLES20.GL_RGBA, GLES20.GL_UNSIGNED_BYTE, dstRgba);
        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, 0);
        return true;
    }

    private boolean ensureRecFbo(int w, int h) {
        if (recFboId != 0 && recFboW == w && recFboH == h) {
            return true;
        }
        if (recFboId != 0) {
            GLES20.glDeleteFramebuffers(1, new int[] { recFboId }, 0);
            recFboId = 0;
        }
        if (recFboTexId != 0) {
            GLES20.glDeleteTextures(1, new int[] { recFboTexId }, 0);
            recFboTexId = 0;
        }
        recFboW = 0;
        recFboH = 0;

        int[] tex = new int[1];
        GLES20.glGenTextures(1, tex, 0);
        int tid = tex[0];
        if (tid == 0) {
            return false;
        }
        GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, tid);
        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR);
        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE);
        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE);
        GLES20.glTexImage2D(GLES20.GL_TEXTURE_2D, 0, GLES20.GL_RGBA, w, h, 0,
                GLES20.GL_RGBA, GLES20.GL_UNSIGNED_BYTE, null);

        int[] fb = new int[1];
        GLES20.glGenFramebuffers(1, fb, 0);
        int fid = fb[0];
        if (fid == 0) {
            GLES20.glDeleteTextures(1, new int[] { tid }, 0);
            return false;
        }
        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, fid);
        GLES20.glFramebufferTexture2D(GLES20.GL_FRAMEBUFFER, GLES20.GL_COLOR_ATTACHMENT0,
                GLES20.GL_TEXTURE_2D, tid, 0);
        int status = GLES20.glCheckFramebufferStatus(GLES20.GL_FRAMEBUFFER);
        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, 0);
        if (status != GLES20.GL_FRAMEBUFFER_COMPLETE) {
            GLES20.glDeleteFramebuffers(1, new int[] { fid }, 0);
            GLES20.glDeleteTextures(1, new int[] { tid }, 0);
            BootLogger.logAlways("vav_rec recFbo incomplete: 0x" + Integer.toHexString(status));
            return false;
        }
        recFboId = fid;
        recFboTexId = tid;
        recFboW = w;
        recFboH = h;
        return true;
    }

    private static SurfaceTexture createSurfaceTexture(final int texId, Handler h) {
        if (h == null) {
            return new SurfaceTexture(texId);
        }
        final SurfaceTexture[] holder = new SurfaceTexture[1];
        final CountDownLatch latch = new CountDownLatch(1);
        if (h.post(new Runnable() {
            @Override
            public void run() {
                try {
                    holder[0] = new SurfaceTexture(texId);
                } catch (Throwable ignored) {
                } finally {
                    latch.countDown();
                }
            }
        })) {
            try {
                latch.await(500L, TimeUnit.MILLISECONDS);
            } catch (InterruptedException ignored) {
            }
        }
        return (holder[0] != null) ? holder[0] : new SurfaceTexture(texId);
    }

    private static float wrapCoord(double v) {
        return (float) (v - Math.floor(v / WORLD_SIZE_M) * WORLD_SIZE_M);
    }

    private void updateWorldFbo(OdometryTracker.Pose pose) {
        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, fboWorldId);
        GLES20.glViewport(0, 0, FBO_SIZE, FBO_SIZE);

        double cs = Math.cos(pose.psi);
        double sn = Math.sin(pose.psi);
        // Center active toroidal guard band near vehicle center (+0.70m) so all 4 VAV corners stay < 6.02m < ACTIVE_HALF_M
        double carCx = pose.x + 0.70 * cs;
        double carCy = pose.y + 0.70 * sn;
        int minCx = (int) Math.floor((carCx - ACTIVE_HALF_M) / CELL_M);
        int maxCx = (int) Math.floor((carCx + ACTIVE_HALF_M) / CELL_M);
        int minCy = (int) Math.floor((carCy - ACTIVE_HALF_M) / CELL_M);
        int maxCy = (int) Math.floor((carCy + ACTIVE_HALF_M) / CELL_M);

        GLES20.glDisable(GLES20.GL_BLEND);
        GLES20.glDisable(GLES20.GL_DEPTH_TEST);
        int clearBits = GLES20.GL_COLOR_BUFFER_BIT | (hasWorldDepth ? GLES20.GL_DEPTH_BUFFER_BIT : 0);
        if (hasWorldDepth) {
            GLES20.glDepthMask(true);
            GLES20.glClearDepthf(1.0f);
        }
        if (lastMinCx == Integer.MIN_VALUE
                || Math.abs(minCx - lastMinCx) >= 32
                || Math.abs(minCy - lastMinCy) >= 32) {
            GLES20.glDisable(GLES20.GL_SCISSOR_TEST);
            GLES20.glClearColor(0f, 0f, 0f, 0f);
            GLES20.glClear(clearBits);
        } else {
            GLES20.glEnable(GLES20.GL_SCISSOR_TEST);
            GLES20.glClearColor(0f, 0f, 0f, 0f);
            if (maxCx > lastMaxCx) {
                for (int cx = Math.max(lastMaxCx + 1, minCx); cx <= maxCx; cx++) {
                    GLES20.glScissor((cx & 63) * CELL_PX, 0, CELL_PX, FBO_SIZE);
                    GLES20.glClear(clearBits);
                }
            }
            if (minCx < lastMinCx) {
                for (int cx = minCx; cx <= Math.min(lastMinCx - 1, maxCx); cx++) {
                    GLES20.glScissor((cx & 63) * CELL_PX, 0, CELL_PX, FBO_SIZE);
                    GLES20.glClear(clearBits);
                }
            }
            if (maxCy > lastMaxCy) {
                for (int cy = Math.max(lastMaxCy + 1, minCy); cy <= maxCy; cy++) {
                    GLES20.glScissor(0, (cy & 63) * CELL_PX, FBO_SIZE, CELL_PX);
                    GLES20.glClear(clearBits);
                }
            }
            if (minCy < lastMinCy) {
                for (int cy = minCy; cy <= Math.min(lastMinCy - 1, maxCy); cy++) {
                    GLES20.glScissor(0, (cy & 63) * CELL_PX, FBO_SIZE, CELL_PX);
                    GLES20.glClear(clearBits);
                }
            }
            GLES20.glDisable(GLES20.GL_SCISSOR_TEST);
        }
        lastMinCx = minCx;
        lastMaxCx = maxCx;
        lastMinCy = minCy;
        lastMaxCy = maxCy;

        boolean useDstOver = (pose.gear == 5);
        float depthBias = useDstOver ? 0.25f : 0.0f;

        float baseX = wrapCoord(pose.x);
        float baseY = wrapCoord(pose.y);
        float minWx = Float.MAX_VALUE;
        float maxWx = -Float.MAX_VALUE;
        float minWy = Float.MAX_VALUE;
        float maxWy = -Float.MAX_VALUE;
        for (int i = 0; i < 4; i++) {
            float xv = cornerXv[i];
            float yv = cornerYv[i];
            float wx = baseX + (float) (cs * xv - sn * yv);
            float wy = baseY + (float) (sn * xv + cs * yv);
            if (wx < minWx) minWx = wx;
            if (wx > maxWx) maxWx = wx;
            if (wy < minWy) minWy = wy;
            if (wy > maxWy) maxWy = wy;
        }

        GLES20.glEnable(GLES20.GL_BLEND);
        if (useDstOver) {
            GLES20.glBlendFunc(GLES20.GL_ONE_MINUS_DST_ALPHA, GLES20.GL_ONE);
        } else {
            GLES20.glBlendFuncSeparate(
                    GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA,
                    GLES20.GL_ONE, GLES20.GL_ONE_MINUS_SRC_ALPHA);
        }
        if (hasWorldDepth) {
            GLES20.glEnable(GLES20.GL_DEPTH_TEST);
            GLES20.glDepthFunc(GLES20.GL_LEQUAL);
            GLES20.glDepthMask(true);
        }

        GLES20.glUseProgram(progFuse);
        GLES20.glActiveTexture(GLES20.GL_TEXTURE0);
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, oesTexId);
        GLES20.glUniform1i(fuseUSCam, 0);
        GLES20.glUniformMatrix4fv(fuseUTexMat, 1, false, texMat, 0);
        GLES20.glUniform4f(fuseUPoseBase, baseX, baseY, (float) cs, (float) sn);
        float camX = (mesh != null && mesh.vehicleProfile != null) ? mesh.vehicleProfile.camX : VavCalibration.CAM_X;
        GLES20.glUniform1f(fuseUCamX, camX);
        double yawRad = Math.toRadians(session != null ? session.config().yawOffsetDeg : 0.0);
        GLES20.glUniform2f(fuseUCamYawCS, (float) Math.cos(yawRad), (float) Math.sin(yawRad));
        GLES20.glUniform1f(fuseUWorldSize, WORLD_SIZE_M);
        GLES20.glUniform1f(fuseUDepthBias, depthBias);
        GLES20.glUniform1f(fuseUPremulOut, useDstOver ? 1.0f : 0.0f);

        float dxN = 5.6f / 720.0f;
        float dyN = 3.0f / 240.0f;
        GLES20.glUniform4f(fuseUSteps,
                texMat[0] * dxN, texMat[1] * dxN,
                texMat[4] * dyN, texMat[5] * dyN);

        int stride = VavMesh.FUSE_FLOATS_PER_VERT * 4;
        fuseVertBuf.position(0);
        GLES20.glEnableVertexAttribArray(fuseAVeh);
        GLES20.glVertexAttribPointer(fuseAVeh, 2, GLES20.GL_FLOAT, false, stride, fuseVertBuf);
        fuseVertBuf.position(2);
        GLES20.glEnableVertexAttribArray(fuseACamUv);
        GLES20.glVertexAttribPointer(fuseACamUv, 2, GLES20.GL_FLOAT, false, stride, fuseVertBuf);
        fuseVertBuf.position(4);
        GLES20.glEnableVertexAttribArray(fuseAMeta);
        GLES20.glVertexAttribPointer(fuseAMeta, 3, GLES20.GL_FLOAT, false, stride, fuseVertBuf);

        int tx0 = (int) Math.floor(minWx / WORLD_SIZE_M);
        int tx1 = (int) Math.floor(maxWx / WORLD_SIZE_M);
        int ty0 = (int) Math.floor(minWy / WORLD_SIZE_M);
        int ty1 = (int) Math.floor(maxWy / WORLD_SIZE_M);
        fuseIdxBuf.position(0);
        for (int tx = tx0; tx <= tx1; tx++) {
            for (int ty = ty0; ty <= ty1; ty++) {
                GLES20.glUniform2f(fuseUTileOff, (float) tx, (float) ty);
                GLES20.glDrawElements(GLES20.GL_TRIANGLES, mesh.fuse.indexCount, GLES20.GL_UNSIGNED_SHORT, fuseIdxBuf);
            }
        }
        if (hasWorldDepth) {
            GLES20.glDisable(GLES20.GL_DEPTH_TEST);
        }
        GLES20.glDisable(GLES20.GL_BLEND);
    }

    private void renderSplitDisplay(OdometryTracker.Pose pose, boolean didFuse,
                                    int outW, int outH, boolean forEncoder, int targetFboId) {
        int vavW = RecordingPolicy.computeScaledVavWidth(outW, outH);
        int liveW = outW - vavW;
        ensureBadgeQuads(liveW, vavW, outH, forEncoder);

        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, targetFboId);
        GLES20.glDisable(GLES20.GL_DEPTH_TEST);
        GLES20.glDisable(GLES20.GL_BLEND);
        GLES20.glDisable(GLES20.GL_SCISSOR_TEST);
        GLES20.glViewport(0, 0, outW, outH);
        GLES20.glClearColor(0.06f, 0.08f, 0.11f, 1.0f);
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT);

        // 1) Left pane: live rear camera
        GLES20.glViewport(0, 0, liveW, outH);
        GLES20.glUseProgram(progLive);
        GLES20.glActiveTexture(GLES20.GL_TEXTURE0);
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, oesTexId);
        GLES20.glUniform1i(liveUSCam, 0);
        GLES20.glUniformMatrix4fv(liveUMat, 1, false, texMat, 0);
        float cropSpan = RecordingPolicy.computeLiveCropSpan(liveW, outH);
        GLES20.glUniform1f(liveUCrop, cropSpan);
        drawFullQuad(liveAPos, liveATex);

        boolean showHud = session != null && session.config().showHudBadge;
        if (showHud) {
            if (!forEncoder && !didFuse) {
                maybeUpdateHudTexture();
            }
            int hudTex = texHudIds[activeHudSlot];
            if (hudTex != 0) {
                GLES20.glEnable(GLES20.GL_BLEND);
                GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA);
                drawSpriteQuad(hudTex, forEncoder ? recHudQuadBuf : hudQuadBuf);
                GLES20.glDisable(GLES20.GL_BLEND);
            }
        }
        if (!forEncoder) {
            maybeUpdateRecBadgeTexture(!didFuse);
            int recTex = texRecIds[activeRecSlot];
            if (recBadgeVisible && recTex != 0) {
                GLES20.glEnable(GLES20.GL_BLEND);
                GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA);
                drawSpriteQuad(recTex, recBadgeQuadBuf);
                GLES20.glDisable(GLES20.GL_BLEND);
            }
        }

        // 2) Right pane: ego-centric Virtual Around View background + floor
        GLES20.glViewport(liveW, 0, vavW, outH);
        GLES20.glUseProgram(progVavBg);
        GLES20.glActiveTexture(GLES20.GL_TEXTURE0);
        GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, texWorldId);
        GLES20.glUniform1i(bgUSWorld, 0);
        GLES20.glUniform4f(bgUPoseBase,
                wrapCoord(pose.x), wrapCoord(pose.y),
                (float) Math.cos(pose.psi), (float) Math.sin(pose.psi));
        GLES20.glUniform1f(bgUWorldSize, WORLD_SIZE_M);
        drawFullQuad(bgAPos, bgATex);

        // 2b) 1 m ego-centric reference grid
        GLES20.glEnable(GLES20.GL_BLEND);
        GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA);
        drawGridLines();

        // 2c) Optional live rear floor wedge over ~26k pixels behind bumper
        boolean liveWedge = session == null || session.config().liveRearWedge;
        if (liveWedge && mesh.wedge.indexCount > 0) {
            drawRearWedge(pose);
        }

        // 3) Dynamic Ackermann wheel-path arcs
        drawAckermannArcs(pose);

        // 4) Soft car shadow + OEM Niro EV top-down sprite
        drawSpriteQuad(texShadowId, shadowQuadBuf);
        drawSpriteQuad(texCarId, spriteQuadBuf);

        // 5) Bottom-right 1.0 m scale bar + optional title pill
        drawScaleBar(vavW, outH);
        if (showHud) {
            drawSpriteQuad(texTitleId, forEncoder ? recTitleQuadBuf : titleQuadBuf);
        }
        GLES20.glDisable(GLES20.GL_BLEND);

        // 6) Thin crisp vertical divider between live rear camera and VAV pane
        GLES20.glViewport(liveW - 1, 0, 2, outH);
        GLES20.glClearColor(0.25f, 0.31f, 0.40f, 1.0f);
        GLES20.glEnable(GLES20.GL_SCISSOR_TEST);
        GLES20.glScissor(liveW - 1, 0, 2, outH);
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT);
        GLES20.glDisable(GLES20.GL_SCISSOR_TEST);
    }

    private void drawFullQuad(int aPosLoc, int aTexLoc) {
        fullQuadBuf.position(0);
        GLES20.glEnableVertexAttribArray(aPosLoc);
        GLES20.glVertexAttribPointer(aPosLoc, 2, GLES20.GL_FLOAT, false, 16, fullQuadBuf);
        fullQuadBuf.position(2);
        GLES20.glEnableVertexAttribArray(aTexLoc);
        GLES20.glVertexAttribPointer(aTexLoc, 2, GLES20.GL_FLOAT, false, 16, fullQuadBuf);
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, 4);
    }

    private void drawGridLines() {
        GLES20.glUseProgram(progColor);
        GLES20.glUniform4f(colUColor, 0.24f, 0.32f, 0.42f, 0.30f);
        GLES20.glLineWidth(1.5f);
        gridBuf.position(0);
        GLES20.glEnableVertexAttribArray(colAPos);
        GLES20.glVertexAttribPointer(colAPos, 2, GLES20.GL_FLOAT, false, 0, gridBuf);
        GLES20.glDrawArrays(GLES20.GL_LINES, 0, mesh.gridVertexCount);
    }

    private void drawRearWedge(OdometryTracker.Pose pose) {
        GLES20.glUseProgram(progWedge);
        GLES20.glActiveTexture(GLES20.GL_TEXTURE0);
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, oesTexId);
        GLES20.glUniform1i(wdgUSCam, 0);
        GLES20.glUniformMatrix4fv(wdgUTexMat, 1, false, texMat, 0);
        float camX = (mesh != null && mesh.vehicleProfile != null) ? mesh.vehicleProfile.camX : VavCalibration.CAM_X;
        GLES20.glUniform1f(wdgUCamX, camX);
        double yawRad = Math.toRadians(session != null ? session.config().yawOffsetDeg : 0.0);
        GLES20.glUniform2f(wdgUCamYawCS, (float) Math.cos(yawRad), (float) Math.sin(yawRad));
        float dxN = 6.0f / 720.0f;
        float dyN = 3.2f / 240.0f;
        GLES20.glUniform4f(wdgUSteps,
                texMat[0] * dxN, texMat[1] * dxN,
                texMat[4] * dyN, texMat[5] * dyN);
        GLES20.glUniform1f(wdgUInpaint, (pose != null && pose.cumDistM < 0.30) ? 1.0f : 0.0f);

        int stride = VavMesh.WEDGE_FLOATS_PER_VERT * 4;
        wedgeVertBuf.position(0);
        GLES20.glEnableVertexAttribArray(wdgAPos);
        GLES20.glVertexAttribPointer(wdgAPos, 2, GLES20.GL_FLOAT, false, stride, wedgeVertBuf);
        wedgeVertBuf.position(2);
        GLES20.glEnableVertexAttribArray(wdgACamUv);
        GLES20.glVertexAttribPointer(wdgACamUv, 2, GLES20.GL_FLOAT, false, stride, wedgeVertBuf);
        wedgeVertBuf.position(4);
        GLES20.glEnableVertexAttribArray(wdgAAlpha);
        GLES20.glVertexAttribPointer(wdgAAlpha, 1, GLES20.GL_FLOAT, false, stride, wedgeVertBuf);

        wedgeIdxBuf.position(0);
        GLES20.glDrawElements(GLES20.GL_TRIANGLES, mesh.wedge.indexCount, GLES20.GL_UNSIGNED_SHORT, wedgeIdxBuf);
    }

    private void drawSpriteQuad(int texId, FloatBuffer buf) {
        GLES20.glUseProgram(progSprite);
        GLES20.glActiveTexture(GLES20.GL_TEXTURE0);
        GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, texId);
        GLES20.glUniform1i(sprUSTex, 0);

        buf.position(0);
        GLES20.glEnableVertexAttribArray(sprAPos);
        GLES20.glVertexAttribPointer(sprAPos, 2, GLES20.GL_FLOAT, false, 16, buf);
        buf.position(2);
        GLES20.glEnableVertexAttribArray(sprATex);
        GLES20.glVertexAttribPointer(sprATex, 2, GLES20.GL_FLOAT, false, 16, buf);
        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, 4);
    }

    private void drawAckermannArcs(OdometryTracker.Pose pose) {
        int gear = pose.gear;
        if (gear != 5 && gear != 7) return;

        OdometryTracker odom = this.odometry;
        VehicleProfile vp = (odom != null) ? odom.vehicleProfile() : VehicleProfile.NIRO_EV;
        double dir = (gear == 5) ? 1.0 : -1.0;
        double baseX = (gear == 5)
                ? (vp.wheelbaseM + 0.05)
                : (-vp.rearOverhangM - 0.05);
        double halfTrack = vp.trackM * 0.5;
        double steerRatio = (odom != null) ? odom.steerRatio() : vp.defaultSteerRatio;
        double sasOff = (odom != null) ? odom.sasOffsetDeg() : 0.0;
        double delta = Math.toRadians((pose.sasDeg - sasOff) / steerRatio);

        GLES20.glUseProgram(progColor);
        if (gear == 5) {
            GLES20.glUniform4f(colUColor, 0.25f, 0.83f, 1.0f, 0.78f);
        } else {
            GLES20.glUniform4f(colUColor, 1.0f, 0.77f, 0.22f, 0.82f);
        }
        GLES20.glLineWidth(3.0f);

        int steps = 20;
        for (int side = 0; side < 2; side++) {
            double yOff = (side == 0) ? halfTrack : -halfTrack;
            for (int k = 0; k < steps; k++) {
                double s = (2.0 * k) / (steps - 1);
                double xv, yv;
                if (Math.abs(delta) < 1e-3) {
                    xv = baseX + dir * s;
                    yv = yOff;
                } else {
                    double rCenter = vp.wheelbaseM / Math.tan(delta);
                    double th = dir * (s / rCenter);
                    double dx = baseX;
                    double dy = yOff - rCenter;
                    xv = dx * Math.cos(th) - dy * Math.sin(th);
                    yv = rCenter + dx * Math.sin(th) + dy * Math.cos(th);
                }
                float ndcX = (float) (-yv / VAV_Y_HALF);
                float ndcY = 2.0f * (float) ((xv - VAV_X_MIN) / (VAV_X_MAX - VAV_X_MIN)) - 1.0f;
                arcVerts[k * 2] = ndcX;
                arcVerts[k * 2 + 1] = ndcY;
            }
            arcBuf.position(0);
            arcBuf.put(arcVerts, 0, steps * 2).position(0);
            GLES20.glEnableVertexAttribArray(colAPos);
            GLES20.glVertexAttribPointer(colAPos, 2, GLES20.GL_FLOAT, false, 0, arcBuf);
            GLES20.glDrawArrays(GLES20.GL_LINES, 0, steps);
        }
    }

    private void drawScaleBar(int vavW, int outH) {
        float scale = outH / 720.0f;
        float x1 = 1.0f - ((24.0f * scale) / (vavW * 0.5f));
        float x0 = x1 - (2.0f / (VAV_Y_HALF * 2.0f));
        float y = -1.0f + ((24.0f * scale) / (outH * 0.5f));
        float tick = (6.0f * scale) / (outH * 0.5f);

        scaleBarVerts[0] = x0; scaleBarVerts[1] = y + tick; scaleBarVerts[2] = x0; scaleBarVerts[3] = y;
        scaleBarVerts[4] = x0; scaleBarVerts[5] = y;        scaleBarVerts[6] = x1; scaleBarVerts[7] = y;
        scaleBarVerts[8] = x1; scaleBarVerts[9] = y;        scaleBarVerts[10] = x1; scaleBarVerts[11] = y + tick;
        arcBuf.position(0);
        arcBuf.put(scaleBarVerts).position(0);
        GLES20.glUseProgram(progColor);
        GLES20.glUniform4f(colUColor, 0.86f, 0.90f, 0.96f, 0.85f);
        GLES20.glLineWidth(2.0f);
        GLES20.glEnableVertexAttribArray(colAPos);
        GLES20.glVertexAttribPointer(colAPos, 2, GLES20.GL_FLOAT, false, 0, arcBuf);
        GLES20.glDrawArrays(GLES20.GL_LINES, 0, 6);
    }

    private void ensureBadgeQuads(int liveW, int vavW, int outH, boolean forEncoder) {
        if (forEncoder) {
            if (cachedRecLiveW == liveW && cachedRecVavW == vavW && cachedRecOutH == outH) {
                return;
            }
            cachedRecLiveW = liveW;
            cachedRecVavW = vavW;
            cachedRecOutH = outH;
            float s = outH / 720.0f;
            fillTopLeftQuad(recHudQuadVerts, liveW, outH, 14f * s, 14f * s, HUD_BMP_W * s, HUD_BMP_H * s);
            recHudQuadBuf.position(0);
            recHudQuadBuf.put(recHudQuadVerts).position(0);

            fillTopLeftQuad(recTitleQuadVerts, vavW, outH, 14f * s, 14f * s, TITLE_BMP_W * s, TITLE_BMP_H * s);
            recTitleQuadBuf.position(0);
            recTitleQuadBuf.put(recTitleQuadVerts).position(0);
            return;
        }
        if (cachedHudLiveW == liveW && cachedTitleVavW == vavW && cachedLayoutViewH == outH) {
            return;
        }
        cachedHudLiveW = liveW;
        cachedTitleVavW = vavW;
        cachedLayoutViewH = outH;

        fillTopLeftQuad(hudQuadVerts, liveW, outH, 14f, 14f, HUD_BMP_W, HUD_BMP_H);
        hudQuadBuf.position(0);
        hudQuadBuf.put(hudQuadVerts).position(0);

        fillTopLeftQuad(titleQuadVerts, vavW, outH, 14f, 14f, TITLE_BMP_W, TITLE_BMP_H);
        titleQuadBuf.position(0);
        titleQuadBuf.put(titleQuadVerts).position(0);

        fillTopLeftQuad(recBadgeQuadVerts, liveW, outH,
                Math.max(14f, liveW - 14f - REC_BMP_W), 14f, REC_BMP_W, REC_BMP_H);
        recBadgeQuadBuf.position(0);
        recBadgeQuadBuf.put(recBadgeQuadVerts).position(0);
    }

    private static void fillTopLeftQuad(float[] dst, int vpW, int vpH, float x, float y, float w, float h) {
        float x0 = -1.0f + 2.0f * (x / vpW);
        float x1 = -1.0f + 2.0f * ((x + w) / vpW);
        float yTop = 1.0f - 2.0f * (y / vpH);
        float yBot = 1.0f - 2.0f * ((y + h) / vpH);

        dst[0] = x0; dst[1]  = yBot; dst[2]  = 0f; dst[3]  = 1f;
        dst[4] = x1; dst[5]  = yBot; dst[6]  = 1f; dst[7]  = 1f;
        dst[8] = x0; dst[9]  = yTop; dst[10] = 0f; dst[11] = 0f;
        dst[12] = x1; dst[13] = yTop; dst[14] = 1f; dst[15] = 0f;
    }

    private void maybeUpdateHudTexture() {
        long now = SystemClock.uptimeMillis();
        if (now - lastHudUploadMs < HUD_UPDATE_INTERVAL_MS && lastHudUploadMs > 0L) {
            return;
        }
        boolean warn = (session != null && session.odometry().isCanIncompatible());
        String text = session != null ? session.hudLine() : "VAV 0.5.18";
        if (text.equals(lastHudText) && warn == lastHudWarn && lastHudUploadMs > 0L) {
            return;
        }
        lastHudText = text;
        lastHudWarn = warn;
        lastHudUploadMs = now;

        hudBmp.eraseColor(Color.TRANSPARENT);
        float tw = Math.min(HUD_BMP_W - 8f, hudTextPaint.measureText(text) + 24f);
        hudBgRect.set(0f, 0f, tw, HUD_BMP_H);
        hudCanvas.drawRoundRect(hudBgRect, 6f, 6f, hudBgPaint);
        hudTextPaint.setColor(warn ? 0xFFFBBF24 : 0xFF4ADE80);
        hudCanvas.drawText(text, 12f, HUD_BMP_H - 11f, hudTextPaint);

        int nextSlot = activeHudSlot ^ 1;
        int targetTex = texHudIds[nextSlot];
        if (targetTex != 0) {
            GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, targetTex);
            GLUtils.texSubImage2D(GLES20.GL_TEXTURE_2D, 0, 0, 0, hudBmp);
            activeHudSlot = nextSlot;
        }
    }

    private void maybeUpdateRecBadgeTexture(boolean allowUpload) {
        int st = (session != null) ? session.recordingState() : RecordingPolicy.REC_STATE_IDLE;
        if (st == RecordingPolicy.REC_STATE_IDLE) {
            recBadgeVisible = false;
            lastRecState = st;
            return;
        }
        long now = SystemClock.uptimeMillis();
        if ((st == RecordingPolicy.REC_STATE_USB_SAVED
                || st == RecordingPolicy.REC_STATE_DISCARDED
                || st == RecordingPolicy.REC_STATE_FAILED)
                && (now - session.recordingStateChangedMs() >= REC_DONE_SHOW_MS)) {
            recBadgeVisible = false;
            return;
        }
        long elapsedMs = (st == RecordingPolicy.REC_STATE_RECORDING && session.recordingStartUptimeMs() > 0L)
                ? Math.max(0L, now - session.recordingStartUptimeMs())
                : 0L;
        long sec = elapsedMs / 1000L;
        recBadgeVisible = true;
        if (!allowUpload) {
            return;
        }
        if (st == lastRecState && (st != RecordingPolicy.REC_STATE_RECORDING || sec == lastRecSec)) {
            return;
        }
        lastRecState = st;
        lastRecSec = sec;

        String label = RecordingPolicy.formatBadgeText(st, elapsedMs);
        if (label.length() == 0) {
            recBadgeVisible = false;
            return;
        }

        int borderCol;
        int dotCol;
        if (st == RecordingPolicy.REC_STATE_RECORDING) {
            borderCol = 0xFFEF4444;
            dotCol = ((sec & 1L) == 0L) ? 0xFFFF3B30 : 0xFF991B1B;
        } else if (st == RecordingPolicy.REC_STATE_SAVING || st == RecordingPolicy.REC_STATE_SAVED) {
            borderCol = 0xFFF59E0B;
            dotCol = 0xFFF59E0B;
        } else if (st == RecordingPolicy.REC_STATE_USB_SAVED) {
            borderCol = 0xFF22C55E;
            dotCol = 0xFF22C55E;
        } else if (st == RecordingPolicy.REC_STATE_DISCARDED) {
            borderCol = 0xFF94A3B8;
            dotCol = 0xFF94A3B8;
        } else {
            borderCol = 0xFFEF4444;
            dotCol = 0xFFEF4444;
        }

        recBmp.eraseColor(Color.TRANSPARENT);
        float textW = recTextPaint.measureText(label);
        float pillW = Math.min(REC_BMP_W - 4f, textW + 42f);
        float left = REC_BMP_W - 2f - pillW;
        recBgRect.set(left, 2f, REC_BMP_W - 2f, REC_BMP_H - 2f);
        recCanvas.drawRoundRect(recBgRect, 17f, 17f, recBgPaint);
        recStrokePaint.setColor(borderCol);
        recCanvas.drawRoundRect(recBgRect, 17f, 17f, recStrokePaint);
        recDotPaint.setColor(dotCol);
        recCanvas.drawCircle(left + 16f, REC_BMP_H * 0.5f, 5.5f, recDotPaint);
        recCanvas.drawText(label, left + 28f, REC_BMP_H - 12.5f, recTextPaint);

        int nextSlot = activeRecSlot ^ 1;
        int targetTex = texRecIds[nextSlot];
        if (targetTex != 0) {
            GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, targetTex);
            GLUtils.texSubImage2D(GLES20.GL_TEXTURE_2D, 0, 0, 0, recBmp);
            activeRecSlot = nextSlot;
        }
    }

    private void checkFrameSanity() {
        try {
            int cx = Math.max(0, (viewW - 640) / 2 - 2);
            int cy = Math.max(0, viewH / 2 - 2);
            sanityBuf.position(0);
            GLES20.glReadPixels(cx, cy, 4, 4, GLES20.GL_RGBA, GLES20.GL_UNSIGNED_BYTE, sanityBuf);
            sanityBuf.position(0);
            long sum = 0L;
            int maxRgb = 0;
            for (int i = 0; i < 16; i++) {
                int r = sanityBuf.get() & 0xFF;
                int g = sanityBuf.get() & 0xFF;
                int b = sanityBuf.get() & 0xFF;
                sanityBuf.get();
                sum += r + g + b;
                if (r > maxRgb) maxRgb = r;
                if (g > maxRgb) maxRgb = g;
                if (b > maxRgb) maxRgb = b;
            }
            double meanLuma = sum / (16.0 * 3.0);
            if (session != null) {
                session.addEvent(String.format(Locale.US, "vav_gl_frame5_luma=%.1f max=%d", meanLuma, maxRgb));
            }
            if (maxRgb == 0 && callbacks != null) {
                callbacks.onBlackFrameDetected();
            }
        } catch (Throwable t) {
            if (session != null) {
                session.addEvent("vav_gl_sanity_err: " + t);
            }
        }
    }

    private void compilePrograms() {
        progLive = buildProgram("LIVE", VS_LIVE, FS_LIVE);
        liveAPos = GLES20.glGetAttribLocation(progLive, "aPos");
        liveATex = GLES20.glGetAttribLocation(progLive, "aTex");
        liveUMat = GLES20.glGetUniformLocation(progLive, "uTexMatrix");
        liveUCrop = GLES20.glGetUniformLocation(progLive, "uCropSpan");
        liveUSCam = GLES20.glGetUniformLocation(progLive, "sCam");

        progFuse = buildProgram("FUSE", VS_FUSE, FS_FUSE);
        fuseAVeh = GLES20.glGetAttribLocation(progFuse, "aVehPos");
        fuseACamUv = GLES20.glGetAttribLocation(progFuse, "aCamUv");
        fuseAMeta = GLES20.glGetAttribLocation(progFuse, "aMeta");
        fuseUPoseBase = GLES20.glGetUniformLocation(progFuse, "uPoseBase");
        fuseUCamX = GLES20.glGetUniformLocation(progFuse, "uCamX");
        fuseUCamYawCS = GLES20.glGetUniformLocation(progFuse, "uCamYawCS");
        fuseUWorldSize = GLES20.glGetUniformLocation(progFuse, "uWorldSize");
        fuseUTileOff = GLES20.glGetUniformLocation(progFuse, "uTileOffset");
        fuseUTexMat = GLES20.glGetUniformLocation(progFuse, "uTexMatrix");
        fuseUDepthBias = GLES20.glGetUniformLocation(progFuse, "uDepthBias");
        fuseUSCam = GLES20.glGetUniformLocation(progFuse, "sCam");
        fuseUSteps = GLES20.glGetUniformLocation(progFuse, "uSteps");
        fuseUPremulOut = GLES20.glGetUniformLocation(progFuse, "uPremulOut");

        progVavBg = buildProgram("VAVBG", VS_VAV_BG, FS_VAV_BG);
        bgAPos = GLES20.glGetAttribLocation(progVavBg, "aPos");
        bgATex = GLES20.glGetAttribLocation(progVavBg, "aTex");
        bgUPoseBase = GLES20.glGetUniformLocation(progVavBg, "uPoseBase");
        bgUWorldSize = GLES20.glGetUniformLocation(progVavBg, "uWorldSize");
        bgUSWorld = GLES20.glGetUniformLocation(progVavBg, "sWorld");

        progWedge = buildProgram("WEDGE", VS_WEDGE, FS_WEDGE);
        wdgAPos = GLES20.glGetAttribLocation(progWedge, "aPos");
        wdgACamUv = GLES20.glGetAttribLocation(progWedge, "aCamUv");
        wdgAAlpha = GLES20.glGetAttribLocation(progWedge, "aAlpha");
        wdgUTexMat = GLES20.glGetUniformLocation(progWedge, "uTexMatrix");
        wdgUCamX = GLES20.glGetUniformLocation(progWedge, "uCamX");
        wdgUCamYawCS = GLES20.glGetUniformLocation(progWedge, "uCamYawCS");
        wdgUSCam = GLES20.glGetUniformLocation(progWedge, "sCam");
        wdgUSteps = GLES20.glGetUniformLocation(progWedge, "uSteps");
        wdgUInpaint = GLES20.glGetUniformLocation(progWedge, "uInpaint");

        progSprite = buildProgram("SPRITE", VS_SPRITE, FS_SPRITE);
        sprAPos = GLES20.glGetAttribLocation(progSprite, "aPos");
        sprATex = GLES20.glGetAttribLocation(progSprite, "aTex");
        sprUSTex = GLES20.glGetUniformLocation(progSprite, "sTex");

        progColor = buildProgram("COLOR", VS_COLOR, FS_COLOR);
        colAPos = GLES20.glGetAttribLocation(progColor, "aPos");
        colUColor = GLES20.glGetUniformLocation(progColor, "uColor");
    }

    private int buildProgram(String tag, String vs, String fs) {
        int v = compileShader(tag + "_VS", GLES20.GL_VERTEX_SHADER, vs);
        int f = compileShader(tag + "_FS", GLES20.GL_FRAGMENT_SHADER, fs);
        int p = GLES20.glCreateProgram();
        GLES20.glAttachShader(p, v);
        GLES20.glAttachShader(p, f);
        GLES20.glLinkProgram(p);
        int[] link = new int[1];
        GLES20.glGetProgramiv(p, GLES20.GL_LINK_STATUS, link, 0);
        if (link[0] == 0) {
            String log = GLES20.glGetProgramInfoLog(p);
            throw new IllegalStateException("Program link failed (" + tag + "): " + log);
        }
        return p;
    }

    private int compileShader(String tag, int type, String src) {
        int s = GLES20.glCreateShader(type);
        GLES20.glShaderSource(s, src);
        GLES20.glCompileShader(s);
        int[] comp = new int[1];
        GLES20.glGetShaderiv(s, GLES20.GL_COMPILE_STATUS, comp, 0);
        if (comp[0] == 0) {
            String log = GLES20.glGetShaderInfoLog(s);
            throw new IllegalStateException("Shader compile failed (" + tag + "): " + log);
        }
        return s;
    }

    private void createOesTexture() {
        int[] t = new int[1];
        GLES20.glGenTextures(1, t, 0);
        oesTexId = t[0];
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, oesTexId);
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR);
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE);
        GLES20.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE);
    }

    private void createWorldFbo() {
        int[] ft = new int[1];
        GLES20.glGenTextures(1, ft, 0);
        texWorldId = ft[0];
        GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, texWorldId);
        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR);
        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_REPEAT);
        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_REPEAT);
        GLES20.glTexImage2D(GLES20.GL_TEXTURE_2D, 0, GLES20.GL_RGBA, FBO_SIZE, FBO_SIZE, 0,
                GLES20.GL_RGBA, GLES20.GL_UNSIGNED_BYTE, null);

        int[] fb = new int[1];
        GLES20.glGenFramebuffers(1, fb, 0);
        fboWorldId = fb[0];
        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, fboWorldId);
        GLES20.glFramebufferTexture2D(GLES20.GL_FRAMEBUFFER, GLES20.GL_COLOR_ATTACHMENT0,
                GLES20.GL_TEXTURE_2D, texWorldId, 0);

        hasWorldDepth = false;
        rboWorldDepthId = 0;
        int[] rb = new int[1];
        GLES20.glGenRenderbuffers(1, rb, 0);
        if (rb[0] != 0) {
            rboWorldDepthId = rb[0];
            GLES20.glBindRenderbuffer(GLES20.GL_RENDERBUFFER, rboWorldDepthId);
            GLES20.glRenderbufferStorage(GLES20.GL_RENDERBUFFER, GLES20.GL_DEPTH_COMPONENT16, FBO_SIZE, FBO_SIZE);
            GLES20.glFramebufferRenderbuffer(GLES20.GL_FRAMEBUFFER, GLES20.GL_DEPTH_ATTACHMENT,
                    GLES20.GL_RENDERBUFFER, rboWorldDepthId);
            GLES20.glBindRenderbuffer(GLES20.GL_RENDERBUFFER, 0);
            int stWithDepth = GLES20.glCheckFramebufferStatus(GLES20.GL_FRAMEBUFFER);
            if (stWithDepth == GLES20.GL_FRAMEBUFFER_COMPLETE) {
                hasWorldDepth = true;
            } else {
                GLES20.glFramebufferRenderbuffer(GLES20.GL_FRAMEBUFFER, GLES20.GL_DEPTH_ATTACHMENT,
                        GLES20.GL_RENDERBUFFER, 0);
                GLES20.glDeleteRenderbuffers(1, new int[] { rboWorldDepthId }, 0);
                rboWorldDepthId = 0;
            }
        }
        int status = GLES20.glCheckFramebufferStatus(GLES20.GL_FRAMEBUFFER);
        if (status != GLES20.GL_FRAMEBUFFER_COMPLETE) {
            throw new IllegalStateException("World FBO incomplete: 0x" + Integer.toHexString(status));
        }
        GLES20.glDisable(GLES20.GL_SCISSOR_TEST);
        GLES20.glClearColor(0f, 0f, 0f, 0f);
        if (hasWorldDepth) {
            GLES20.glDepthMask(true);
            GLES20.glClearDepthf(1.0f);
            GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
        } else {
            GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT);
        }
        GLES20.glBindFramebuffer(GLES20.GL_FRAMEBUFFER, 0);
    }

    private void createCarAndBadgeTextures(Context appCtx, ProbeSession sess) {
        ensureStaticAssets(appCtx);
        synchronized (ASSET_LOCK) {
            texCarId = uploadBitmapTexture(cachedCarBmp);
            texShadowId = uploadBitmapTexture(cachedShadowBmp);
            texTitleId = uploadBitmapTexture(cachedTitleBmp);
        }

        if (hudBmp != null && !hudBmp.isRecycled()) {
            hudBmp.recycle();
        }
        hudBmp = Bitmap.createBitmap(HUD_BMP_W, HUD_BMP_H, Bitmap.Config.ARGB_8888);
        hudCanvas = new Canvas(hudBmp);
        hudBgPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
        hudBgPaint.setColor(0xB40E121A);
        hudTextPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
        hudTextPaint.setColor(0xFF4ADE80);
        hudTextPaint.setTextSize(18f);
        hudTextPaint.setTypeface(Typeface.create(Typeface.MONOSPACE, Typeface.BOLD));

        String initial = sess != null ? sess.hudLine() : "VAV 0.5.23";
        lastHudText = initial;
        hudBmp.eraseColor(Color.TRANSPARENT);
        float tw = Math.min(HUD_BMP_W - 8f, hudTextPaint.measureText(initial) + 24f);
        hudCanvas.drawRoundRect(new RectF(0f, 0f, tw, HUD_BMP_H), 6f, 6f, hudBgPaint);
        hudCanvas.drawText(initial, 12f, HUD_BMP_H - 11f, hudTextPaint);
        texHudIds[0] = uploadBitmapTexture(hudBmp);
        texHudIds[1] = uploadBitmapTexture(hudBmp);
        activeHudSlot = 0;
        lastHudUploadMs = (sess != null) ? SystemClock.uptimeMillis() : 0L;

        if (recBmp != null && !recBmp.isRecycled()) {
            recBmp.recycle();
        }
        recBmp = Bitmap.createBitmap(REC_BMP_W, REC_BMP_H, Bitmap.Config.ARGB_8888);
        recCanvas = new Canvas(recBmp);
        recBgPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
        recBgPaint.setColor(0xCC0E121A);
        recStrokePaint = new Paint(Paint.ANTI_ALIAS_FLAG);
        recStrokePaint.setStyle(Paint.Style.STROKE);
        recStrokePaint.setStrokeWidth(2.0f);
        recDotPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
        recDotPaint.setStyle(Paint.Style.FILL);
        recTextPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
        recTextPaint.setColor(0xFFF8FAFC);
        recTextPaint.setTextSize(18f);
        recTextPaint.setTypeface(Typeface.create(Typeface.SANS_SERIF, Typeface.BOLD));
        recBmp.eraseColor(Color.TRANSPARENT);
        texRecIds[0] = uploadBitmapTexture(recBmp);
        texRecIds[1] = uploadBitmapTexture(recBmp);
        activeRecSlot = 0;
        lastRecState = -1;
        lastRecSec = -1L;
        recBadgeVisible = false;
    }

    private static Bitmap buildTitleBadgeBitmap() {
        Bitmap bmp = Bitmap.createBitmap(TITLE_BMP_W, TITLE_BMP_H, Bitmap.Config.ARGB_8888);
        Canvas c = new Canvas(bmp);
        Paint bg = new Paint(Paint.ANTI_ALIAS_FLAG);
        bg.setColor(0xB40E121A);
        Paint tp = new Paint(Paint.ANTI_ALIAS_FLAG);
        tp.setColor(0xFFEBF2FC);
        tp.setTextSize(17f);
        tp.setTypeface(Typeface.create(Typeface.SANS_SERIF, Typeface.BOLD));
        c.drawRoundRect(new RectF(0f, 0f, TITLE_BMP_W, TITLE_BMP_H), 6f, 6f, bg);
        c.drawText("VIRTUAL AROUND VIEW", 12f, TITLE_BMP_H - 11f, tp);
        return bmp;
    }

    private static Bitmap loadOemCarBitmap(Context context) {
        try {
            int resId = context.getResources().getIdentifier("cam_pdw_car", "drawable", context.getPackageName());
            if (resId == 0) return null;
            BitmapFactory.Options opts = new BitmapFactory.Options();
            opts.inScaled = false;
            Bitmap raw = BitmapFactory.decodeResource(context.getResources(), resId, opts);
            if (raw == null) return null;
            int w = raw.getWidth();
            int h = raw.getHeight();
            int[] px = new int[w * h];
            raw.getPixels(px, 0, w, 0, 0, w, h);
            int minX = w, minY = h, maxX = -1, maxY = -1;
            for (int y = 0; y < h; y++) {
                int rowOff = y * w;
                for (int x = 0; x < w; x++) {
                    if (((px[rowOff + x] >>> 24) & 0xFF) >= 20) {
                        if (x < minX) minX = x;
                        if (x > maxX) maxX = x;
                        if (y < minY) minY = y;
                        if (y > maxY) maxY = y;
                    }
                }
            }
            if (maxX < minX || maxY < minY) {
                raw.recycle();
                return null;
            }
            Bitmap cropped = Bitmap.createBitmap(raw, minX, minY, (maxX - minX) + 1, (maxY - minY) + 1);
            if (cropped != raw) raw.recycle();
            Bitmap scaled = Bitmap.createScaledBitmap(cropped, 256, 512, true);
            if (scaled != cropped) cropped.recycle();
            return scaled;
        } catch (Throwable t) {
            RearCameraHooks.logBoot("VavGlRenderer loadOemCar err: " + t);
            return null;
        }
    }

    private static Bitmap buildProceduralCarBitmap() {
        Bitmap bmp = Bitmap.createBitmap(256, 512, Bitmap.Config.ARGB_8888);
        Canvas c = new Canvas(bmp);
        Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        p.setColor(Color.argb(248, 52, 60, 74));
        c.drawRoundRect(new RectF(16f, 6f, 240f, 506f), 36f, 36f, p);
        p.setStyle(Paint.Style.STROKE);
        p.setStrokeWidth(4f);
        p.setColor(Color.argb(255, 190, 204, 222));
        c.drawRoundRect(new RectF(16f, 6f, 240f, 506f), 36f, 36f, p);
        p.setStyle(Paint.Style.FILL);
        p.setColor(Color.argb(255, 24, 30, 40));
        c.drawRoundRect(new RectF(36f, 118f, 220f, 200f), 14f, 14f, p);
        p.setColor(Color.argb(255, 72, 82, 96));
        c.drawRoundRect(new RectF(40f, 206f, 216f, 408f), 14f, 14f, p);
        p.setColor(Color.argb(255, 24, 30, 40));
        c.drawRoundRect(new RectF(44f, 414f, 212f, 466f), 12f, 12f, p);
        return bmp;
    }

    private static Bitmap buildShadowBitmap(Bitmap carBmp) {
        int w = carBmp.getWidth();
        int h = carBmp.getHeight();
        int[] src = new int[w * h];
        carBmp.getPixels(src, 0, w, 0, 0, w, h);
        for (int i = 0; i < src.length; i++) {
            int a = (src[i] >>> 24) & 0xFF;
            int sa = (int) (a * 0.45f);
            src[i] = (sa << 24);
        }
        Bitmap sh = Bitmap.createBitmap(src, w, h, Bitmap.Config.ARGB_8888);
        Bitmap tiny = Bitmap.createScaledBitmap(sh, 64, 128, true);
        Bitmap soft = Bitmap.createScaledBitmap(tiny, 128, 256, true);
        sh.recycle();
        tiny.recycle();
        return soft;
    }

    private static int uploadBitmapTexture(Bitmap bmp) {
        int[] t = new int[1];
        GLES20.glGenTextures(1, t, 0);
        int id = t[0];
        GLES20.glBindTexture(GLES20.GL_TEXTURE_2D, id);
        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR);
        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_S, GLES20.GL_CLAMP_TO_EDGE);
        GLES20.glTexParameteri(GLES20.GL_TEXTURE_2D, GLES20.GL_TEXTURE_WRAP_T, GLES20.GL_CLAMP_TO_EDGE);
        GLUtils.texImage2D(GLES20.GL_TEXTURE_2D, 0, bmp, 0);
        return id;
    }

    private static FloatBuffer makeFloatBuffer(float[] data) {
        FloatBuffer fb = ByteBuffer.allocateDirect(data.length * 4)
                .order(ByteOrder.nativeOrder()).asFloatBuffer();
        fb.put(data).position(0);
        return fb;
    }

    private static ShortBuffer makeShortBuffer(short[] data) {
        ShortBuffer sb = ByteBuffer.allocateDirect(data.length * 2)
                .order(ByteOrder.nativeOrder()).asShortBuffer();
        sb.put(data).position(0);
        return sb;
    }
}
