#!/usr/bin/env python3
"""
Offline Virtual Around View (VisioPark 1-style BEV temporal mosaicing) prototype
built from real Kia Niro EV vav-probe session data (frames + HSCAN telemetry).

Never writes to the source USB session directory; writes all outputs under --out.
"""

import argparse
import csv
import io
import json
import math
import os
import zipfile
from dataclasses import asdict, dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont
from scipy.ndimage import binary_dilation, gaussian_filter, laplace, map_coordinates
from scipy.optimize import minimize

DEFAULT_SESSION = r"J:\VAV_PROBE\session-20261129-220322"
DEFAULT_OUT = os.path.join("out", "vav_demo", "session-20261129-220322")
DEFAULT_APK = (
    r"G:\github\HKG_headunit_syanal\telemetry_app_dump_niro\system_files\app\HKMC_RearCamera.apk"
)

# Kia Niro EV (DE_PE) body dimensions (meters, origin = rear axle center on ground Z=0)
NIRO_WHEELBASE_M = 2.700
NIRO_STEER_RATIO = 14.5
NIRO_REAR_OVERHANG_M = 0.855   # X_rear_bumper = -0.855
NIRO_FRONT_OVERHANG_M = 0.820  # X_front_bumper = +3.520
NIRO_LENGTH_M = 4.375
NIRO_WIDTH_MIRRORS_M = 1.940   # sprite width incl. side mirrors for visual footprint
NIRO_TRACK_M = 1.565

GEAR_NAMES = {0: "P", 5: "D", 6: "N", 7: "R"}


@dataclass
class CameraCalibration:
    fx: float = 492.4268
    fy: float = 374.4510
    k1: float = 0.0235
    k2: float = 0.1552
    cx: float = 635.5000
    cy: float = 405.9306
    pitch_deg: float = 39.7956
    roll_deg: float = -0.7787
    yaw_deg: float = 1.8065
    cam_z: float = 0.8523
    cam_x: float = -0.8662
    lag_ms: float = 769.2117
    img_w: int = 1280
    img_h: int = 720


@dataclass
class OdometryData:
    ts_ms: np.ndarray
    xs: np.ndarray
    ys: np.ndarray
    psis: np.ndarray
    sas_deg: np.ndarray
    gear: np.ndarray
    speed_kph: np.ndarray
    cum_dist_m: np.ndarray

    def pose_at(self, t_ms: float) -> Tuple[float, float, float]:
        x = float(np.interp(t_ms, self.ts_ms, self.xs))
        y = float(np.interp(t_ms, self.ts_ms, self.ys))
        psi = float(np.interp(t_ms, self.ts_ms, self.psis))
        return x, y, psi

    def state_at(self, t_ms: float) -> Tuple[float, float, float, float, int, float, float]:
        x, y, psi = self.pose_at(t_ms)
        sas = float(np.interp(t_ms, self.ts_ms, self.sas_deg))
        spd = float(np.interp(t_ms, self.ts_ms, self.speed_kph))
        dist = float(np.interp(t_ms, self.ts_ms, self.cum_dist_m))
        idx = int(np.clip(np.searchsorted(self.ts_ms, t_ms, side="right") - 1, 0, len(self.gear) - 1))
        g = int(self.gear[idx])
        return x, y, psi, sas, g, spd, dist


def load_odometry(
    session_dir: str,
    wheelbase: float = NIRO_WHEELBASE_M,
    steer_ratio: float = NIRO_STEER_RATIO,
) -> OdometryData:
    """Load telemetry.csv, apply physical EV trough-reversal filter, and integrate Ackermann odometry."""
    tel_path = os.path.join(session_dir, "telemetry.csv")
    last_sas = 0.0
    last_gear = 7
    pts: List[Tuple[int, int, float, float, float]] = []

    with open(tel_path, "r", newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            t = int(r["t_ms"])
            if r["sas_deg"]:
                last_sas = float(r["sas_deg"])
            if r["gear"]:
                last_gear = int(r["gear"])
            if r["fn_hex"] == "0x29" and r["whl_rl"] and r["whl_rr"]:
                pts.append((t, last_gear, last_sas, float(r["whl_rl"]), float(r["whl_rr"])))

    if not pts:
        raise RuntimeError(f"No WHL_SPD11 (0x29) records found in {tel_path}")

    init_gear = pts[0][1]
    cur_sign = -1 if init_gear == 7 else 1
    signs: List[int] = []
    for i, (_t, g, _s, rl, rr) in enumerate(pts):
        v = 0.5 * (rl + rr)
        des = 1 if g == 5 else (-1 if g == 7 else 0)
        if des == 0:
            signs.append(cur_sign if v > 0.10 else 0)
        elif des == cur_sign:
            signs.append(cur_sign)
        else:
            if v <= 0.15:
                cur_sign = des
            else:
                v_prev = 0.5 * (pts[i - 1][3] + pts[i - 1][4]) if i > 0 else v
                if v > v_prev + 0.02 and v_prev <= 0.40:
                    cur_sign = des
            signs.append(cur_sign)

    n = len(pts)
    ts = np.empty(n, dtype=np.float64)
    xs = np.empty(n, dtype=np.float64)
    ys = np.empty(n, dtype=np.float64)
    psis = np.empty(n, dtype=np.float64)
    sas_arr = np.empty(n, dtype=np.float64)
    gear_arr = np.empty(n, dtype=np.int32)
    spd_arr = np.empty(n, dtype=np.float64)
    dist_arr = np.empty(n, dtype=np.float64)

    x = y = psi = dist = 0.0
    ts[0] = pts[0][0]
    xs[0] = ys[0] = psis[0] = dist_arr[0] = 0.0
    gear_arr[0] = pts[0][1]
    sas_arr[0] = pts[0][2]
    spd_arr[0] = 0.5 * (pts[0][3] + pts[0][4])

    for i in range(1, n):
        t, g, s, rl, rr = pts[i]
        dt = (t - pts[i - 1][0]) / 1000.0
        v_kph = 0.5 * (rl + rr)
        if 0.0 < dt < 0.5:
            v_mps = signs[i] * v_kph / 3.6
            omega = (v_mps / wheelbase) * math.tan(math.radians(s / steer_ratio))
            psi_mid = psi + 0.5 * omega * dt
            x += v_mps * math.cos(psi_mid) * dt
            y += v_mps * math.sin(psi_mid) * dt
            psi += omega * dt
            dist += abs(v_mps) * dt
        ts[i] = t
        xs[i] = x
        ys[i] = y
        psis[i] = psi
        sas_arr[i] = s
        gear_arr[i] = g
        spd_arr[i] = v_kph
        dist_arr[i] = dist

    return OdometryData(
        ts_ms=ts,
        xs=xs,
        ys=ys,
        psis=psis,
        sas_deg=sas_arr,
        gear=gear_arr,
        speed_kph=spd_arr,
        cum_dist_m=dist_arr,
    )


def project_ground_to_image(
    xv: np.ndarray, yv: np.ndarray, cal: CameraCalibration
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Project ground points (xv, yv, Z=0) in vehicle frame to camera image pixels (u, v)."""
    dx = -(xv - cal.cam_x)
    dy = -yv
    dz = cal.cam_z

    yaw = math.radians(cal.yaw_deg)
    pitch = math.radians(cal.pitch_deg)
    roll = math.radians(cal.roll_deg)
    cy_yaw, sy_yaw = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)

    pf = dx * cy_yaw + dy * sy_yaw
    pr = -dx * sy_yaw + dy * cy_yaw
    pd = dz

    zc = pf * cp + pd * sp
    yc = -pf * sp + pd * cp
    xc = pr

    xc2 = xc * cr - yc * sr
    yc2 = xc * sr + yc * cr

    valid = zc > 0.05
    inv_z = np.where(valid, 1.0 / np.maximum(zc, 0.05), 0.0)
    xn = xc2 * inv_z
    yn = yc2 * inv_z
    r = np.hypot(xn, yn)
    th = np.arctan(r)
    t2 = th * th
    thd = th * (1.0 + cal.k1 * t2 + cal.k2 * t2 * t2)
    sc = np.where(r > 1e-8, thd / np.maximum(r, 1e-8), 1.0)

    u = cal.cx + cal.fx * sc * xn
    v = cal.cy + cal.fy * sc * yn
    return u, v, valid


def build_frame_valid_mask(im_rgb: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    Build masks & thin-gap fallback inpaint for 1280x720 rear camera frame:
      - hard_valid: boolean mask excluding dilated PGS guidelines & rear bumper
      - soft_weight: smooth feather mask (0 inside excluded guidelines/bumper, 0..1 near borders)
      - glare_factor: attenuation weight for blown-out specular ceiling light reflections
      - inpainted_rgb: thin guideline gaps filled from neighboring floor pixels (tiny weight only when mosaic empty)
    """
    H, W = im_rgb.shape[:2]
    r = im_rgb[:, :, 0].astype(np.int16)
    g = im_rgb[:, :, 1].astype(np.int16)
    b = im_rgb[:, :, 2].astype(np.int16)

    # Strict high-chroma thresholds: catches PGS guidelines completely while rejecting orange floor & pillar light
    blue = (b > 110) & (b - r > 55) & (b - g > 40)
    red = (r > 135) & (r - g > 65) & (r - b > 65)
    yellow = (r > 150) & (g > 130) & (g - b > 62) & (r - b > 72) & (r - g < 38) & (g - r < 25)

    guide = binary_dilation(blue | red | yellow, structure=np.ones((3, 3), dtype=bool), iterations=5)

    ys_g, xs_g = np.mgrid[0:H, 0:W]
    sx = (xs_g - (W * 0.5)) / (W * 0.5)
    bumper_y = (620.0 + 22.0 * (1.0 - sx * sx)) * (H / 720.0)
    bumper = ys_g >= bumper_y

    # Inner floor crop excluding top horizon walls/bumpers & bumper lip
    v_top = 280.0
    in_fov = (xs_g >= 24) & (xs_g <= W - 25) & (ys_g >= v_top) & (~bumper)
    hard_valid = in_fov & (~guide)

    # Smooth vignette / border feather; keep dilated guide/bumper strictly 0 for hard_valid
    u_feather = np.clip(np.minimum(xs_g - 24.0, (W - 25.0) - xs_g) / 36.0, 0.0, 1.0)
    v_top_feather = np.clip((ys_g - v_top) / 42.0, 0.0, 1.0)
    v_bot_feather = np.clip((bumper_y - ys_g) / 14.0, 0.0, 1.0)

    guide_soft = 1.0 - gaussian_filter(guide.astype(np.float32), sigma=1.6)
    guide_soft = np.where(guide, 0.0, np.clip(guide_soft, 0.0, 1.0))

    soft_weight = (
        hard_valid.astype(np.float32) * u_feather * v_top_feather * v_bot_feather * guide_soft
    ).astype(np.float32)

    glare = (r > 232) & (g > 232) & (b > 232)
    glare_factor = np.where(glare, 0.15, 1.0).astype(np.float32)

    # Fast Gaussian-normalized inpaint strictly for masked floor guidelines (used only at weight 0.025 when empty)
    inpainted = im_rgb.astype(np.float32).copy()
    floor_guide = guide & in_fov
    if floor_guide.any():
        valid_f = (~guide).astype(np.float32)
        denom = gaussian_filter(valid_f, sigma=7.0) + 1e-4
        for ch in range(3):
            blurred = gaussian_filter(inpainted[:, :, ch] * valid_f, sigma=7.0) / denom
            inpainted[:, :, ch] = np.where(floor_guide, blurred, inpainted[:, :, ch])

    return hard_valid, soft_weight, glare_factor, inpainted


def refine_calibration(
    cal_init: CameraCalibration,
    odom: OdometryData,
    frames_meta: List[dict],
    session_dir: str,
) -> CameraCalibration:
    """Optionally refine camera calibration using multi-frame ground-plane normalized cross-correlation."""
    pairs_a = [(0, 14), (10, 15), (15, 80), (74, 80), (78, 84)]
    pairs_b = [(20, 26), (24, 30), (30, 38), (38, 46), (46, 52), (24, 50), (54, 64)]
    all_pairs = [p for p in pairs_a + pairs_b if p[0] < len(frames_meta) and p[1] < len(frames_meta)]
    needed = sorted(set(i for p in all_pairs for i in p))

    imgs_rgb: Dict[int, np.ndarray] = {}
    masks: Dict[int, np.ndarray] = {}
    ftms: Dict[int, int] = {}
    for idx in needed:
        path = os.path.join(session_dir, "frames", frames_meta[idx]["file_name"])
        im_full = np.array(Image.open(path))
        hv, _, _, _ = build_frame_valid_mask(im_full)
        im_half = np.array(Image.fromarray(im_full).resize((640, 360), Image.BILINEAR)).astype(np.float32)
        hv_half = np.array(Image.fromarray(hv.astype(np.uint8) * 255).resize((640, 360), Image.BILINEAR)) > 230
        imgs_rgb[idx] = im_half
        masks[idx] = hv_half.astype(np.float32)
        ftms[idx] = int(frames_meta[idx]["t_ms"])

    WX, WY = np.meshgrid(np.linspace(-2.8, 4.5, 92), np.linspace(-2.0, 3.5, 70))
    WX_f, WY_f = WX.ravel(), WY.ravel()

    def loss(p):
        c_try = CameraCalibration(
            fx=p[0], fy=p[1], k1=p[2], k2=p[3], cx=cal_init.cx, cy=p[4],
            pitch_deg=p[5], roll_deg=p[6], yaw_deg=p[7], cam_z=p[8], cam_x=p[9], lag_ms=p[10],
        )
        proj = {}
        for idx in needed:
            px, py, pp = odom.pose_at(ftms[idx] - c_try.lag_ms)
            cs, sn = math.cos(pp), math.sin(pp)
            dxw, dyw = WX_f - px, WY_f - py
            xv = cs * dxw + sn * dyw
            yv = -sn * dxw + cs * dyw
            d_beh = -(xv - c_try.cam_x)
            u, v, val = project_ground_to_image(xv, yv, c_try)
            val = val & (d_beh > 0.15) & (d_beh < 4.0) & (u >= 25) & (u <= 1255) & (v >= 270) & (v <= 605)
            rgb = np.zeros((len(WX_f), 3), dtype=np.float32)
            mv = np.zeros(len(WX_f), dtype=np.float32)
            if val.any():
                mv[val] = map_coordinates(masks[idx], [v[val] * 0.5, u[val] * 0.5], order=1)
                for ch in range(3):
                    rgb[val, ch] = map_coordinates(imgs_rgb[idx][:, :, ch], [v[val] * 0.5, u[val] * 0.5], order=1)
            proj[idx] = (rgb, (mv > 0.9) & val)

        nccs, mads = [], []
        for ia, ib in all_pairs:
            ra, ma = proj[ia]
            rb, mb = proj[ib]
            ok = ma & mb
            if ok.sum() < 80:
                nccs.append(0.0)
                mads.append(60.0)
            else:
                a, b = ra[ok], rb[ok]
                a0, b0 = a - a.mean(axis=0), b - b.mean(axis=0)
                nccs.append(float((a0 * b0).sum() / (np.sqrt((a0 * a0).sum() * (b0 * b0).sum()) + 1e-6)))
                mads.append(float(np.mean(np.abs(a - b))))
        return (1.0 - float(np.mean(nccs))) + 0.004 * float(np.mean(mads))

    p0 = [
        cal_init.fx, cal_init.fy, cal_init.k1, cal_init.k2, cal_init.cy,
        cal_init.pitch_deg, cal_init.roll_deg, cal_init.yaw_deg,
        cal_init.cam_z, cal_init.cam_x, cal_init.lag_ms,
    ]
    bounds = [
        (420, 660), (300, 480), (-0.40, 0.15), (-0.20, 0.20), (300, 450),
        (28, 48), (-3.0, 3.0), (-4.0, 4.0), (0.75, 1.02), (-0.98, -0.68), (600, 1150),
    ]
    res = minimize(loss, p0, method="Powell", bounds=bounds, options={"maxiter": 15, "ftol": 1e-4})
    bp = res.x
    return CameraCalibration(
        fx=float(bp[0]), fy=float(bp[1]), k1=float(bp[2]), k2=float(bp[3]),
        cx=cal_init.cx, cy=float(bp[4]), pitch_deg=float(bp[5]), roll_deg=float(bp[6]),
        yaw_deg=float(bp[7]), cam_z=float(bp[8]), cam_x=float(bp[9]), lag_ms=float(bp[10]),
    )


def align_frame_timestamps(
    session_dir: str,
    frames_meta: List[dict],
    odom: OdometryData,
    cal: CameraCalibration,
) -> Tuple[List[float], List[bool], List[float]]:
    """
    Recover true monotonic capture timestamp t* for every frame along odometry trajectory,
    removing V4L2/SW-JPEG buffer stall & jump jitter from v0.2.0 captures.
    """
    n_frames = len(frames_meta)
    fast_imgs: List[np.ndarray] = []
    fast_masks: List[np.ndarray] = []

    for meta in frames_meta:
        im_path = os.path.join(session_dir, "frames", meta["file_name"])
        im = np.array(Image.open(im_path).resize((320, 180), Image.BILINEAR))
        r = im[:, :, 0].astype(np.int16)
        g = im[:, :, 1].astype(np.int16)
        b = im[:, :, 2].astype(np.int16)
        blue = (b > 105) & (b - r > 45) & (b - g > 32)
        red = (r > 130) & (r - g > 55) & (r - b > 55)
        yellow = (r > 145) & (g > 125) & (g - b > 52) & (r - b > 62) & (r - g < 42) & (g - r < 28)
        guide = binary_dilation(blue | red | yellow, iterations=2)
        h_s, w_s = im.shape[:2]
        ys_g, xs_g = np.mgrid[0:h_s, 0:w_s]
        sx = (xs_g - w_s * 0.5) / (w_s * 0.5)
        bumper_y = (618.0 + 22.0 * (1.0 - sx * sx)) * (h_s / 720.0)
        valid = (~guide) & (ys_g >= 70) & (ys_g < bumper_y) & (xs_g >= 6) & (xs_g <= w_s - 7)
        fast_imgs.append(im.astype(np.float32))
        fast_masks.append(valid)

    gx = np.linspace(-2.95, -1.05, 30, dtype=np.float32)
    gy = np.linspace(-1.85, 1.85, 46, dtype=np.float32)
    GX, GY = np.meshgrid(gx, gy)
    GX_f, GY_f = GX.ravel(), GY.ravel()
    UA, VA, VALA = project_ground_to_image(GX_f, GY_f, cal)
    in_a = VALA & (UA >= 28.0) & (UA <= 1252.0) & (VA >= 280.0) & (VA <= 618.0)
    GX_a, GY_a = GX_f[in_a], GY_f[in_a]
    UA_4, VA_4 = UA[in_a] * 0.25, VA[in_a] * 0.25
    UAI = np.clip(np.rint(UA_4).astype(np.int32), 0, 319)
    VAI = np.clip(np.rint(VA_4).astype(np.int32), 0, 179)

    def get_ref_samples(idx: int) -> Tuple[np.ndarray, np.ndarray]:
        ok = fast_masks[idx][VAI, UAI]
        rgb = np.empty((int(ok.sum()), 3), dtype=np.float32)
        for ch in range(3):
            rgb[:, ch] = map_coordinates(fast_imgs[idx][:, :, ch], [VA_4[ok], UA_4[ok]], order=1)
        return rgb, ok

    def pair_ncc(
        ref_rgb: np.ndarray,
        ref_ok: np.ndarray,
        pose_ref: Tuple[float, float, float],
        idx_cur: int,
        pose_cur: Tuple[float, float, float],
    ) -> Tuple[float, int]:
        xr, yr, pr = pose_ref
        xc, yc, pc = pose_cur
        cr, sr = math.cos(pr), math.sin(pr)
        wx = xr + cr * GX_a[ref_ok] - sr * GY_a[ref_ok]
        wy = yr + sr * GX_a[ref_ok] + cr * GY_a[ref_ok]
        cc, sc = math.cos(pc), math.sin(pc)
        dxw, dyw = wx - xc, wy - yc
        xvc = cc * dxw + sc * dyw
        yvc = -sc * dxw + cc * dyw
        ub, vb, valb = project_ground_to_image(xvc, yvc, cal)
        okb = valb & (ub >= 28.0) & (ub <= 1252.0) & (vb >= 280.0) & (vb <= 618.0)
        if int(okb.sum()) < 150:
            return -1.0, 0
        ub4, vb4 = ub[okb] * 0.25, vb[okb] * 0.25
        ubi = np.clip(np.rint(ub4).astype(np.int32), 0, 319)
        vbi = np.clip(np.rint(vb4).astype(np.int32), 0, 179)
        mb = fast_masks[idx_cur][vbi, ubi]
        n = int(mb.sum())
        if n < 120:
            return -1.0, n
        ub4, vb4 = ub4[mb], vb4[mb]
        a = ref_rgb[okb][mb]
        b = np.empty_like(a)
        for ch in range(3):
            b[:, ch] = map_coordinates(fast_imgs[idx_cur][:, :, ch], [vb4, ub4], order=1)
        a0 = a - a.mean(axis=0)
        b0 = b - b.mean(axis=0)
        ncc = float((a0 * b0).sum() / (np.sqrt((a0 * a0).sum() * (b0 * b0).sum()) + 1e-6))
        return ncc, n

    t0_star = max(0.0, float(int(frames_meta[0]["t_ms"])) - cal.lag_ms)
    t_stars: List[float] = [t0_star]
    is_stale: List[bool] = [False]
    pair_nccs: List[float] = [1.0]

    ref_idx = 0
    ref_t = t0_star
    ref_rgb, ref_ok = get_ref_samples(0)

    for idx in range(1, n_frames):
        t_ms = int(frames_meta[idx]["t_ms"])
        t_prior = max(t_stars[-1], float(t_ms) - cal.lag_ms)
        mad = float(
            np.mean(np.abs(fast_imgs[idx][70:155, 40:280] - fast_imgs[ref_idx][70:155, 40:280]))
        )
        if mad < 4.5:
            is_stale.append(True)
            _x, _y, _p, _s, _g, spd_kph, _d = odom.state_at(t_prior)
            t_stars.append(ref_t if spd_kph > 0.15 else t_prior)
            pair_nccs.append(0.98)
            continue

        is_stale.append(False)
        pose_ref = odom.pose_at(ref_t)
        t_lo = max(t_stars[-1], float(t_ms) - 1500.0)
        t_hi = max(t_lo + 10.0, float(t_ms) - 120.0)

        best_obj, best_t, best_ncc = -9.0, t_prior, -1.0
        for tc in np.linspace(t_lo, t_hi, 30):
            ncc, n = pair_ncc(ref_rgb, ref_ok, pose_ref, idx, odom.pose_at(float(tc)))
            prior = -0.04 * (((float(t_ms) - float(tc)) - cal.lag_ms) / 1000.0) ** 2
            if n >= 120 and (ncc + prior) > best_obj:
                best_obj, best_t, best_ncc = ncc + prior, float(tc), ncc

        for tc in np.linspace(max(t_lo, best_t - 50.0), min(t_hi, best_t + 50.0), 11):
            ncc, n = pair_ncc(ref_rgb, ref_ok, pose_ref, idx, odom.pose_at(float(tc)))
            prior = -0.04 * (((float(t_ms) - float(tc)) - cal.lag_ms) / 1000.0) ** 2
            if n >= 120 and (ncc + prior) > best_obj:
                best_obj, best_t, best_ncc = ncc + prior, float(tc), ncc

        t_stars.append(best_t)
        pair_nccs.append(best_ncc)

        px0, py0, p0 = pose_ref
        px1, py1, p1 = odom.pose_at(best_t)
        if math.hypot(px1 - px0, py1 - py0) >= 0.18 or abs(math.degrees(p1 - p0)) >= 3.0 or best_ncc < 0.70:
            ref_idx = idx
            ref_t = best_t
            ref_rgb, ref_ok = get_ref_samples(idx)

    return t_stars, is_stale, pair_nccs


def smoothstep(edge0: float, edge1: float, x: np.ndarray) -> np.ndarray:
    t = np.clip((x - edge0) / (edge1 - edge0), 0.0, 1.0)
    return (t * t * (3.0 - 2.0 * t)).astype(np.float32)


class BevMosaic:
    """
    Persistent world-frame BEV mosaic grid.
    Convention: +X_w is UP (row=0 -> x_max), +Y_w is LEFT (col=0 -> y_max).
    """

    def __init__(
        self,
        x_min: float,
        x_max: float,
        y_min: float,
        y_max: float,
        px_per_m: float = 60.0,
        mode: str = "sharp",
    ):
        self.px_per_m = float(px_per_m)
        self.mode = mode
        self.x_min = float(x_min)
        self.y_min = float(y_min)
        self.w = int(math.ceil((y_max - y_min) * px_per_m))
        self.h = int(math.ceil((x_max - x_min) * px_per_m))
        self.x_max = self.x_min + self.h / px_per_m
        self.y_max = self.y_min + self.w / px_per_m

        self.canvas_rgb = np.zeros((self.h, self.w, 3), dtype=np.float32)
        self.canvas_w = np.zeros((self.h, self.w), dtype=np.float32)
        self.best_d = np.full((self.h, self.w), 99.0, dtype=np.float32)
        self.best_score = np.zeros((self.h, self.w), dtype=np.float32)
        self.last_idx = np.full((self.h, self.w), -999, dtype=np.int32)

        # World coordinate grids matching row/col
        rows = np.arange(self.h, dtype=np.float32)
        cols = np.arange(self.w, dtype=np.float32)
        self.wx_1d = self.x_max - (rows + 0.5) / self.px_per_m
        self.wy_1d = self.y_max - (cols + 0.5) / self.px_per_m

    def fuse_frame(
        self,
        im_inpainted: np.ndarray,
        hard_valid: np.ndarray,
        soft_weight: np.ndarray,
        glare_factor: np.ndarray,
        pose: Tuple[float, float, float],
        cal: CameraCalibration,
        frame_idx: int = 0,
    ) -> Tuple[int, float]:
        px, py, psi = pose
        cs, sn = math.cos(psi), math.sin(psi)
        r_roi = 4.2
        r0 = max(0, int((self.x_max - (px + r_roi)) * self.px_per_m))
        r1 = min(self.h, int((self.x_max - (px - r_roi)) * self.px_per_m) + 1)
        c0 = max(0, int((self.y_max - (py + r_roi)) * self.px_per_m))
        c1 = min(self.w, int((self.y_max - (py - r_roi)) * self.px_per_m) + 1)
        if r1 <= r0 or c1 <= c0:
            return 0, 1.0

        wx_sub = self.wx_1d[r0:r1, None]
        wy_sub = self.wy_1d[None, c0:c1]
        dxw = wx_sub - px
        dyw = wy_sub - py

        xv = cs * dxw + sn * dyw
        yv = -sn * dxw + cs * dyw
        d_beh = -(xv - cal.cam_x)

        if self.mode == "sharp":
            cone = (d_beh >= 0.14) & (d_beh <= 2.55) & (np.abs(yv) <= 2.45)
            v_lo = 285.0
        elif self.mode == "smooth":
            cone = (d_beh >= 0.14) & (d_beh <= 2.48) & (np.abs(yv) <= 2.35)
            v_lo = 285.0
        else:
            cone = (d_beh >= 0.14) & (d_beh <= 2.65) & (np.abs(yv) <= 2.55)
            v_lo = 280.0
        if not cone.any():
            return 0, 1.0

        xv_c = xv[cone]
        yv_c = yv[cone]
        d_c = d_beh[cone]
        u, v, val = project_ground_to_image(xv_c, yv_c, cal)
        in_img = val & (u >= 24.0) & (u <= cal.img_w - 25.0) & (v >= v_lo) & (v <= 622.0)
        if not in_img.any():
            return 0, 1.0

        u_f = u[in_img]
        v_f = v[in_img]
        d_f = d_c[in_img]
        y_f = yv_c[in_img]

        rr_roi, cc_roi = np.nonzero(cone)
        rr_f = rr_roi[in_img] + r0
        cc_f = cc_roi[in_img] + c0

        # Check bumper boundary strictly (never use bumper pixels even as fallback)
        sx_f = (u_f - (cal.img_w * 0.5)) / (cal.img_w * 0.5)
        bumper_v = 620.0 + 22.0 * (1.0 - sx_f * sx_f)
        above_bumper = v_f < bumper_v
        if not above_bumper.any():
            return 0, 1.0
        u_f, v_f, d_f, y_f = u_f[above_bumper], v_f[above_bumper], d_f[above_bumper], y_f[above_bumper]
        rr_f, cc_f = rr_f[above_bumper], cc_f[above_bumper]

        # Distinguish genuine unmasked pixels vs thin guideline-inpainted fallback
        u0 = np.clip(np.floor(u_f).astype(np.int32), 0, cal.img_w - 2)
        v0 = np.clip(np.floor(v_f).astype(np.int32), 0, cal.img_h - 2)
        clean_bilin = (
            hard_valid[v0, u0]
            & hard_valid[v0, u0 + 1]
            & hard_valid[v0 + 1, u0]
            & hard_valid[v0 + 1, u0 + 1]
        )

        sample_rgb = np.empty((len(u_f), 3), dtype=np.float32)
        for ch in range(3):
            sample_rgb[:, ch] = map_coordinates(im_inpainted[:, :, ch], [v_f, u_f], order=1, mode="nearest")

        w_soft = map_coordinates(soft_weight, [v_f, u_f], order=1, mode="nearest")
        w_glare = map_coordinates(glare_factor, [v_f, u_f], order=1, mode="nearest")

        if self.mode == "smooth":
            near_fade = smoothstep(0.14, 0.36, d_f)
            far_fade = 1.0 - smoothstep(1.75, 2.45, d_f)
            side_fade = 1.0 - smoothstep(1.45, 2.30, np.abs(y_f))
            edge_feather_all = near_fade * far_fade * side_fade * np.clip(w_soft / 0.55, 0.0, 1.0)

            d_w = np.exp(-((d_f - 0.65) / 0.90) ** 2)
            y_w = np.exp(-(y_f / 1.55) ** 2)
            score = np.where(clean_bilin, edge_feather_all * d_w * y_w * w_glare, 0.01)

            keep = clean_bilin | (score > 0.005)
            if not keep.any():
                return 0, 1.0

            rr_f = rr_f[keep]
            cc_f = cc_f[keep]
            score = score[keep]
            edge_feather = edge_feather_all[keep]
            sample_rgb = sample_rgb[keep]
            is_real = clean_bilin[keep]

            cur_w = self.canvas_w[rr_f, cc_f]
            cur_rgb = self.canvas_rgb[rr_f, cc_f]
            cur_score = self.best_score[rr_f, cc_f]
            cur_last_idx = self.last_idx[rr_f, cc_f]

            gain = 1.0
            overlap = is_real & (cur_w > 0.35) & (score > 0.15)
            if int(overlap.sum()) >= 250:
                l_new = np.median(sample_rgb[overlap].mean(axis=1))
                l_old = np.median(cur_rgb[overlap].mean(axis=1))
                if l_new > 15.0 and l_old > 15.0:
                    gain = float(np.clip(l_old / l_new, 0.92, 1.08))
                    sample_rgb = np.clip(sample_rgb * gain, 0.0, 255.0)

            first = cur_w <= 1e-4
            is_revisit = (frame_idx - cur_last_idx) >= 14
            eff_cur = np.where(is_revisit, cur_score * 0.28, cur_score * 0.88)
            ratio = (score - eff_cur) / (score + eff_cur + 0.08)
            sig = 1.0 / (1.0 + np.exp(-6.0 * np.clip(ratio, -3.0, 3.0)))

            alpha = np.where(first, 1.0, np.where(is_real, sig * edge_feather * 0.88, 0.0))[:, None]

            self.canvas_rgb[rr_f, cc_f] = (1.0 - alpha) * cur_rgb + alpha * sample_rgb
            w_fill = np.where(is_real, np.clip(edge_feather * 1.6, 0.12, 1.0), 0.12)
            self.canvas_w[rr_f, cc_f] = np.where(first, w_fill, np.where(is_real, np.maximum(cur_w, w_fill), cur_w))
            self.best_score[rr_f, cc_f] = np.where(
                first,
                score,
                np.where(
                    is_real,
                    np.maximum(np.where(is_revisit, cur_score * 0.45, cur_score * 0.99), score * (0.4 + 0.6 * sig)),
                    cur_score,
                ),
            )
            self.last_idx[rr_f, cc_f] = np.where(is_real & (alpha[:, 0] > 0.25), frame_idx, cur_last_idx)
            return int((first | (is_real & (alpha[:, 0] > 0.02))).sum()), gain

        if self.mode == "sharp":
            score = np.where(
                clean_bilin,
                w_soft * np.exp(-((d_f - 0.55) / 0.85) ** 2) * np.exp(-(y_f / 1.85) ** 2) * w_glare,
                0.01,
            )
            keep = clean_bilin | (score > 0.005)
            if not keep.any():
                return 0, 1.0

            rr_f = rr_f[keep]
            cc_f = cc_f[keep]
            d_f_k = d_f[keep]
            score = score[keep]
            w_soft_k = w_soft[keep]
            sample_rgb = sample_rgb[keep]
            is_real = clean_bilin[keep]

            cur_w = self.canvas_w[rr_f, cc_f]
            cur_rgb = self.canvas_rgb[rr_f, cc_f]
            cur_score = self.best_score[rr_f, cc_f]
            cur_last_idx = self.last_idx[rr_f, cc_f]

            gain = 1.0
            overlap = is_real & (cur_w > 0.35) & (score > 0.18)
            if int(overlap.sum()) >= 250:
                l_new = np.median(sample_rgb[overlap].mean(axis=1))
                l_old = np.median(cur_rgb[overlap].mean(axis=1))
                if l_new > 15.0 and l_old > 15.0:
                    gain = float(np.clip(l_old / l_new, 0.92, 1.08))
                    sample_rgb = np.clip(sample_rgb * gain, 0.0, 255.0)

            first = cur_w <= 1e-4
            revisit = is_real & ((frame_idx - cur_last_idx) >= 14) & (score >= 0.24)
            better = is_real & (score >= cur_score)
            write = first | revisit | better

            # Smooth cone perimeter feather prevents crescent step seams at far range while keeping core razor sharp
            far_fade = np.clip((2.55 - d_f_k) / 0.45, 0.0, 1.0)
            edge_feather = np.clip(w_soft_k / 0.55, 0.0, 1.0) * far_fade
            alpha = np.where(first, 1.0, np.where(write, 0.85 * edge_feather, 0.0))[:, None]

            self.canvas_rgb[rr_f, cc_f] = (1.0 - alpha) * cur_rgb + alpha * sample_rgb
            w_fill = np.where(is_real, np.clip(w_soft_k * 1.6, 0.15, 1.0), 0.15)
            self.canvas_w[rr_f, cc_f] = np.where(
                first,
                w_fill,
                np.where(write, np.maximum(cur_w, np.clip(w_soft_k * 1.6, 0.0, 1.0)), cur_w),
            )
            self.best_score[rr_f, cc_f] = np.where(
                first | revisit, score, np.where(better, np.maximum(cur_score, score), cur_score)
            )
            self.last_idx[rr_f, cc_f] = np.where(is_real & write, frame_idx, cur_last_idx)
            return int(write.sum()), gain

        geom_w = np.exp(-((d_f - 0.68) / 1.00) ** 2) * np.exp(-(y_f / 2.25) ** 2)
        w_q = np.where(clean_bilin, np.maximum(w_soft, 0.04) * geom_w * w_glare, 0.025 * geom_w)

        keep = w_q > 0.005
        if not keep.any():
            return 0, 1.0

        rr_f = rr_f[keep]
        cc_f = cc_f[keep]
        d_f = d_f[keep]
        w_q = w_q[keep]
        sample_rgb = sample_rgb[keep]
        is_real = clean_bilin[keep]

        cur_w = self.canvas_w[rr_f, cc_f]
        cur_rgb = self.canvas_rgb[rr_f, cc_f]
        cur_d = self.best_d[rr_f, cc_f]

        gain = 1.0
        overlap = is_real & (cur_w > 0.35) & (w_q > 0.15)
        if int(overlap.sum()) >= 250:
            l_new = np.median(sample_rgb[overlap].mean(axis=1))
            l_old = np.median(cur_rgb[overlap].mean(axis=1))
            if l_new > 15.0 and l_old > 15.0:
                gain = float(np.clip(l_old / l_new, 0.90, 1.10))
                sample_rgb = np.clip(sample_rgb * gain, 0.0, 255.0)

        first = cur_w <= 1e-4
        closeness_boost = np.clip((cur_d / np.maximum(d_f, 0.30)) ** 1.6, 0.5, 3.2)
        eff_new = w_q * closeness_boost
        alpha = np.where(first, 1.0, np.where(is_real, eff_new / (eff_new + 0.65 * cur_w), 0.0))[:, None]

        self.canvas_rgb[rr_f, cc_f] = (1.0 - alpha) * cur_rgb + alpha * sample_rgb
        self.canvas_w[rr_f, cc_f] = np.where(
            first, w_q, np.where(is_real, np.minimum(cur_w * 0.90 + w_q, 4.0), cur_w)
        )
        self.best_d[rr_f, cc_f] = np.where(first | is_real, np.minimum(cur_d, d_f), cur_d)
        return len(rr_f), gain

    def to_image(self, trajectory: Optional[List[Tuple[float, float]]] = None) -> Image.Image:
        bg = np.array([20.0, 25.0, 34.0], dtype=np.float32)
        alpha = np.clip(self.canvas_w / 0.12, 0.0, 1.0)[:, :, None]
        comp = np.clip(bg * (1.0 - alpha) + self.canvas_rgb * alpha, 0.0, 255.0).astype(np.uint8)
        im = Image.fromarray(comp)
        draw = ImageDraw.Draw(im)

        # Draw subtle 1 m world grid on background / floor border
        x_int0 = math.ceil(self.x_min)
        x_int1 = math.floor(self.x_max)
        for xg in range(x_int0, x_int1 + 1):
            r = int(round((self.x_max - xg) * self.px_per_m))
            if 0 <= r < self.h:
                draw.line([(0, r), (self.w - 1, r)], fill=(52, 66, 86), width=1)
        y_int0 = math.ceil(self.y_min)
        y_int1 = math.floor(self.y_max)
        for yg in range(y_int0, y_int1 + 1):
            c = int(round((self.y_max - yg) * self.px_per_m))
            if 0 <= c < self.w:
                draw.line([(c, 0), (c, self.h - 1)], fill=(52, 66, 86), width=1)

        if trajectory and len(trajectory) > 1:
            pts_px = [
                (
                    float((self.y_max - py) * self.px_per_m),
                    float((self.x_max - px) * self.px_per_m),
                )
                for px, py in trajectory
            ]
            draw.line(pts_px, fill=(56, 224, 168), width=2)
            draw.ellipse([pts_px[0][0] - 5, pts_px[0][1] - 5, pts_px[0][0] + 5, pts_px[0][1] + 5], fill=(80, 180, 255))
            draw.ellipse([pts_px[-1][0] - 5, pts_px[-1][1] - 5, pts_px[-1][0] + 5, pts_px[-1][1] + 5], fill=(255, 190, 60))

        return im


def load_car_sprite(apk_path: str, px_per_m: float = 80.0) -> Tuple[Image.Image, Image.Image]:
    """Load orthographic OEM top-view sprite from HKMC_RearCamera.apk or build a clean procedural fallback."""
    target_w = int(round(NIRO_WIDTH_MIRRORS_M * px_per_m))
    target_h = int(round(NIRO_LENGTH_M * px_per_m))
    sprite: Optional[Image.Image] = None

    if apk_path and os.path.isfile(apk_path):
        try:
            with zipfile.ZipFile(apk_path) as z:
                raw = z.read("res/drawable-nodpi/cam_pdw_car.png")
            im = Image.open(io.BytesIO(raw)).convert("RGBA")
            arr = np.array(im)
            ys, xs = np.where(arr[:, :, 3] >= 20)
            if len(xs) > 0 and len(ys) > 0:
                cropped = im.crop((int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1))
                sprite = cropped.resize((target_w, target_h), Image.LANCZOS)
        except Exception:
            sprite = None

    if sprite is None:
        sprite = Image.new("RGBA", (target_w, target_h), (0, 0, 0, 0))
        d = ImageDraw.Draw(sprite)
        d.rounded_rectangle([10, 4, target_w - 11, target_h - 5], radius=24, fill=(45, 52, 64, 248), outline=(180, 195, 215, 255), width=2)
        d.polygon([(26, 85), (target_w - 27, 85), (target_w - 34, 150), (33, 150)], fill=(22, 28, 38, 255))
        d.rounded_rectangle([30, 156, target_w - 31, target_h - 68], radius=10, fill=(65, 74, 88, 255))
        d.polygon([(34, target_h - 64), (target_w - 35, target_h - 64), (target_w - 26, target_h - 26), (25, target_h - 26)], fill=(22, 28, 38, 255))

    # Build soft drop shadow strictly under opaque silhouette
    alpha_mask = sprite.split()[3]
    shadow = Image.new("RGBA", (target_w + 18, target_h + 18), (0, 0, 0, 0))
    sh_alpha = alpha_mask.point(lambda a: int(a * 0.55))
    sh_layer = Image.new("RGBA", sprite.size, (0, 0, 0, 255))
    sh_layer.putalpha(sh_alpha)
    shadow.paste(sh_layer, (9, 11))
    shadow = shadow.filter(ImageFilter.GaussianBlur(radius=5.0))
    return sprite, shadow


def get_font(size: int, bold: bool = False) -> ImageFont.ImageFont:
    candidates = (
        [r"C:\Windows\Fonts\malgunbd.ttf", r"C:\Windows\Fonts\seguisb.ttf", r"C:\Windows\Fonts\arialbd.ttf"]
        if bold
        else [r"C:\Windows\Fonts\malgun.ttf", r"C:\Windows\Fonts\segoeui.ttf", r"C:\Windows\Fonts\arial.ttf"]
    )
    for path in candidates:
        if os.path.isfile(path):
            try:
                return ImageFont.truetype(path, size=size)
            except Exception:
                pass
    return ImageFont.load_default()


def draw_ackermann_arcs(
    draw: ImageDraw.ImageDraw,
    sas_deg: float,
    gear: int,
    px_per_m: float,
    x_top_m: float,
    y_left_m: float,
) -> None:
    """Draw predicted left/right wheel path arcs onto the 640x720 ego-centric VAV viewport."""
    if gear not in (5, 7):
        return
    direction = 1.0 if gear == 5 else -1.0
    base_x = NIRO_WHEELBASE_M + 0.05 if gear == 5 else -NIRO_REAR_OVERHANG_M - 0.05
    arc_len = 2.0
    half_track = NIRO_TRACK_M * 0.5

    delta = math.radians(sas_deg / NIRO_STEER_RATIO)
    color = (64, 212, 255, 190) if gear == 5 else (255, 196, 56, 200)

    s_vals = np.linspace(0.0, arc_len, 22)
    for y_off in (+half_track, -half_track):
        pts_px: List[Tuple[float, float]] = []
        if abs(delta) < 1e-3:
            for s in s_vals:
                xv = base_x + direction * s
                yv = y_off
                pts_px.append(((y_left_m - yv) * px_per_m, (x_top_m - xv) * px_per_m))
        else:
            r_center = NIRO_WHEELBASE_M / math.tan(delta)
            # Track radius at rear axle for outer/inner sides: signed radius = r_center - y_off
            r_side = r_center - y_off
            for s in s_vals:
                # Angle traveled around ICR by rear-axle midpoint is theta = direction * s / r_center
                th = direction * (s / r_center)
                # Wheel point starts at (base_x, y_off) in body frame -> ICR is at (0, r_center)
                dx = base_x
                dy = y_off - r_center
                xv = dx * math.cos(th) - dy * math.sin(th)
                yv = r_center + dx * math.sin(th) + dy * math.cos(th)
                pts_px.append(((y_left_m - yv) * px_per_m, (x_top_m - xv) * px_per_m))

        for k in range(0, len(pts_px) - 1, 2):
            draw.line([pts_px[k], pts_px[k + 1]], fill=color, width=3)


class EgoViewportRenderer:
    """Renders 640x720 ego-centric Virtual Around View from the persistent world BevMosaic."""

    def __init__(self, car_sprite: Image.Image, car_shadow: Image.Image):
        self.w = 640
        self.h = 720
        self.px_per_m = 80.0
        self.x_top_m = 5.2
        self.y_left_m = 4.0

        rows = np.arange(self.h, dtype=np.float32)
        cols = np.arange(self.w, dtype=np.float32)
        self.xv_grid = (self.x_top_m - (rows + 0.5) / self.px_per_m)[:, None]
        self.yv_grid = (self.y_left_m - (cols + 0.5) / self.px_per_m)[None, :]

        # Base dark slate automotive grid (computed once)
        bg = np.full((self.h, self.w, 3), (20, 25, 34), dtype=np.uint8)
        bg_im = Image.fromarray(bg)
        gd = ImageDraw.Draw(bg_im)
        for xg in range(-3, 6):
            r = int(round((self.x_top_m - xg) * self.px_per_m))
            if 0 <= r < self.h:
                gd.line([(0, r), (self.w - 1, r)], fill=(34, 44, 58), width=1)
        for yg in range(-3, 4):
            c = int(round((self.y_left_m - yg) * self.px_per_m))
            if 0 <= c < self.w:
                gd.line([(c, 0), (c, self.h - 1)], fill=(34, 44, 58), width=1)
        self.bg_rgb = np.array(bg_im, dtype=np.float32)

        self.car_sprite = car_sprite
        self.car_shadow = car_shadow
        self.car_row = int(round((self.x_top_m - NIRO_FRONT_OVERHANG_M - NIRO_WHEELBASE_M) * self.px_per_m))
        self.car_col = int(round(self.w * 0.5 - car_sprite.width * 0.5))
        self.font_sm = get_font(15, bold=True)
        self.font_xs = get_font(13, bold=False)

    def render(
        self,
        mosaic: BevMosaic,
        pose: Tuple[float, float, float],
        sas_deg: float,
        gear: int,
        sharpen_percent: int = 0,
    ) -> Image.Image:
        px, py, psi = pose
        cs, sn = math.cos(psi), math.sin(psi)

        wx = px + cs * self.xv_grid - sn * self.yv_grid
        wy = py + sn * self.xv_grid + cs * self.yv_grid

        src_r = ((mosaic.x_max - wx) * mosaic.px_per_m - 0.5).ravel()
        src_c = ((mosaic.y_max - wy) * mosaic.px_per_m - 0.5).ravel()

        in_bounds = (
            (src_r >= 0.0) & (src_r <= mosaic.h - 1.0)
            & (src_c >= 0.0) & (src_c <= mosaic.w - 1.0)
        )

        sampled_rgb = np.zeros((self.h * self.w, 3), dtype=np.float32)
        sampled_w = np.zeros(self.h * self.w, dtype=np.float32)
        if in_bounds.any():
            rr_ok = src_r[in_bounds]
            cc_ok = src_c[in_bounds]
            sampled_w[in_bounds] = map_coordinates(mosaic.canvas_w, [rr_ok, cc_ok], order=1, mode="constant", cval=0.0)
            for ch in range(3):
                sampled_rgb[in_bounds, ch] = map_coordinates(
                    mosaic.canvas_rgb[:, :, ch], [rr_ok, cc_ok], order=1, mode="constant", cval=0.0
                )

        sampled_rgb = sampled_rgb.reshape(self.h, self.w, 3)
        alpha = np.clip(sampled_w.reshape(self.h, self.w) / 0.12, 0.0, 1.0)[:, :, None]
        comp = np.clip(self.bg_rgb * (1.0 - alpha) + sampled_rgb * alpha, 0.0, 255.0).astype(np.uint8)

        floor_im = Image.fromarray(comp)
        if sharpen_percent > 0:
            floor_im = floor_im.filter(ImageFilter.UnsharpMask(radius=1.0, percent=sharpen_percent, threshold=3))
        out = floor_im.convert("RGBA")

        # Draw dynamic predicted wheel paths + subtle rear sonar cone tint
        arc_layer = Image.new("RGBA", (self.w, self.h), (0, 0, 0, 0))
        ad = ImageDraw.Draw(arc_layer)
        draw_ackermann_arcs(ad, sas_deg, gear, self.px_per_m, self.x_top_m, self.y_left_m)
        out = Image.alpha_composite(out, arc_layer)

        # Paste soft drop shadow + Niro EV orthographic top-down sprite
        out.paste(self.car_shadow, (self.car_col - 9, self.car_row - 9), self.car_shadow)
        out.paste(self.car_sprite, (self.car_col, self.car_row), self.car_sprite)

        # Crisp top label + 1m scale bar
        od = ImageDraw.Draw(out)
        od.rounded_rectangle([14, 14, 290, 44], radius=6, fill=(14, 18, 26, 195), outline=(64, 82, 108, 220), width=1)
        od.text((24, 21), "VIRTUAL AROUND VIEW (TOP)", font=self.font_sm, fill=(235, 242, 252, 255))

        # 1m scale bar bottom-right
        sx1 = self.w - 22
        sx0 = sx1 - int(round(self.px_per_m))
        sy = self.h - 24
        od.line([(sx0, sy - 5), (sx0, sy), (sx1, sy), (sx1, sy - 5)], fill=(220, 230, 245, 220), width=2)
        od.text((sx0 + 26, sy - 20), "1.0 m", font=self.font_xs, fill=(220, 230, 245, 230))

        return out.convert("RGB")


def compose_split_frame(
    im_cam_rgb: np.ndarray,
    vav_img: Image.Image,
    t_ms: int,
    gear: int,
    spd_kph: float,
    sas_deg: float,
    dist_m: float,
    fused_count: int,
    font_hud: ImageFont.ImageFont,
    font_small: ImageFont.ImageFont,
    mode_tag: str = "SHARP VAV",
) -> Image.Image:
    """Compose Gen5W-proportioned split screen: 1140x720 live rear camera + 640x720 Virtual Around View."""
    # Center-crop 1280x720 -> 1140x720 to match HKMC_RearCamera preview-size=1140x720 cleanly
    x0 = (im_cam_rgb.shape[1] - 1140) // 2
    cam_crop = Image.fromarray(im_cam_rgb[:, x0 : x0 + 1140]).convert("RGBA")

    # Top sleek telemetry HUD pill
    cd = ImageDraw.Draw(cam_crop)
    gear_str = GEAR_NAMES.get(gear, str(gear))
    hud_txt = (
        f"REAR LIVE (1280x720)  |  {mode_tag}  |  GEAR: {gear_str}  |  SPD: {spd_kph:.2f} km/h  |  "
        f"SAS: {sas_deg:+.1f} deg  |  DIST: {dist_m:.2f} m  |  t={t_ms/1000.0:4.1f}s  |  MEM:{fused_count}"
    )
    cd.rounded_rectangle([14, 14, 1118, 44], radius=6, fill=(14, 18, 26, 195), outline=(56, 224, 168, 200), width=1)
    cd.text((26, 20), hud_txt, font=font_hud, fill=(238, 245, 255, 255))

    canvas = Image.new("RGB", (1780, 720), (16, 20, 28))
    canvas.paste(cam_crop.convert("RGB"), (0, 0))
    canvas.paste(vav_img, (1140, 0))
    # Thin crisp divider between camera & VAV panes
    dv = ImageDraw.Draw(canvas)
    dv.line([(1139, 0), (1139, 719)], fill=(65, 80, 102), width=2)
    return canvas


def build_calibration_check(
    session_dir: str,
    frames_meta: List[dict],
    odom: OdometryData,
    cal: CameraCalibration,
    out_path: str,
) -> None:
    """Create diagnostic panel proving guideline projection, masking, and BEV rectification on key frames."""
    sample_idxs = [i for i in (0, 20, 35, 50) if i < len(frames_meta)]
    cols = len(sample_idxs)
    pw, ph = 640, 360
    bev_w, bev_h = 360, 360
    sheet = Image.new("RGB", (cols * pw, ph * 2 + bev_h), (18, 22, 30))
    font = get_font(18, bold=True)

    for col_i, idx in enumerate(sample_idxs):
        meta = frames_meta[idx]
        t_ms = int(meta["t_ms"])
        im = np.array(Image.open(os.path.join(session_dir, "frames", meta["file_name"])))
        hard_valid, _soft_w, _gf, inpainted = build_frame_valid_mask(im)

        # Row 0: Original frame + projected BEV metric ground grid (0.5m steps from 0.5..3.0m behind bumper)
        top_im = Image.fromarray(im).copy()
        td = ImageDraw.Draw(top_im)
        for d in (0.5, 1.0, 1.5, 2.0, 2.5, 3.0):
            ys_l = np.linspace(-1.0, 1.0, 30)
            xs_l = np.full_like(ys_l, -NIRO_REAR_OVERHANG_M - d)
            u, v, val = project_ground_to_image(xs_l, ys_l, cal)
            pts = [(float(uu), float(vv)) for uu, vv, ok in zip(u, v, val) if ok and 0 <= uu < 1280 and 0 <= vv < 720]
            if len(pts) >= 2:
                td.line(pts, fill=(0, 255, 170), width=3)
        for y_side in (-1.0, 0.0, 1.0):
            xs_l = np.linspace(-NIRO_REAR_OVERHANG_M - 0.3, -NIRO_REAR_OVERHANG_M - 3.2, 30)
            ys_l = np.full_like(xs_l, y_side)
            u, v, val = project_ground_to_image(xs_l, ys_l, cal)
            pts = [(float(uu), float(vv)) for uu, vv, ok in zip(u, v, val) if ok and 0 <= uu < 1280 and 0 <= vv < 720]
            if len(pts) >= 2:
                td.line(pts, fill=(0, 220, 255), width=3)
        td.text((16, 14), f"f_{idx:03d} t={t_ms/1000:.1f}s + Metric BEV Grid", font=get_font(26, bold=True), fill=(0, 255, 170))
        sheet.paste(top_im.resize((pw, ph), Image.BILINEAR), (col_i * pw, 0))

        # Row 1: Guideline + Bumper exclusion mask visualization (red tint = excluded)
        mask_vis = im.astype(np.float32).copy()
        excl = ~hard_valid
        mask_vis[excl, 0] = np.clip(mask_vis[excl, 0] * 0.45 + 140.0, 0, 255)
        mask_vis[excl, 1] *= 0.35
        mask_vis[excl, 2] *= 0.35
        mid_im = Image.fromarray(mask_vis.astype(np.uint8))
        md = ImageDraw.Draw(mid_im)
        md.text((16, 14), f"Excluded Guidelines & Bumper Mask", font=get_font(26, bold=True), fill=(255, 220, 90))
        sheet.paste(mid_im.resize((pw, ph), Image.BILINEAR), (col_i * pw, ph))

        # Row 2: Single-frame rectified BEV wedge
        px_per_m = 65.0
        rows_b = np.arange(bev_h, dtype=np.float32)
        cols_b = np.arange(bev_w, dtype=np.float32)
        xv_g = (-0.5 - rows_b / px_per_m)[:, None]
        yv_g = ((bev_w * 0.5 - cols_b) / px_per_m)[None, :]
        u, v, val = project_ground_to_image(xv_g, yv_g, cal)
        d_b = -(xv_g - cal.cam_x)
        ok = val & (d_b >= 0.14) & (d_b <= 2.65) & (u >= 24) & (u <= 1255) & (v >= 280) & (v <= 620)
        bev_rgb = np.full((bev_h, bev_w, 3), (20, 25, 34), dtype=np.uint8)
        if ok.any():
            uu = u[ok]
            vv = v[ok]
            sx_o = (uu - 640.0) / 640.0
            above_b = vv < (620.0 + 22.0 * (1.0 - sx_o * sx_o))
            rr_o, cc_o = np.nonzero(ok)
            rr_o, cc_o = rr_o[above_b], cc_o[above_b]
            uu, vv = uu[above_b], vv[above_b]
            for ch in range(3):
                bev_rgb[rr_o, cc_o, ch] = np.clip(
                    map_coordinates(inpainted[:, :, ch], [vv, uu], order=1), 0, 255
                ).astype(np.uint8)
        bev_im = Image.fromarray(bev_rgb)
        bd = ImageDraw.Draw(bev_im)
        bd.text((10, 10), f"Single-Frame Masked BEV", font=font, fill=(235, 242, 252))
        sheet.paste(bev_im, (col_i * pw + (pw - bev_w) // 2, ph * 2))

    sheet.save(out_path)


def build_before_after_comparison(baseline_dir: str, sharp_dir: str, out_path: str) -> None:
    """Create side-by-side comparison sheet + apples-to-apples Laplacian sharpness metric."""
    base_world_path = os.path.join(baseline_dir, "02_world_mosaic_full.png")
    sharp_world_path = os.path.join(sharp_dir, "02_world_mosaic_full.png")
    base_kf_path = os.path.join(baseline_dir, "03_vav_split_keyframes.png")
    sharp_kf_path = os.path.join(sharp_dir, "03_vav_split_keyframes.png")

    base_w_im = Image.open(base_world_path).convert("RGB")
    sharp_w_im = Image.open(sharp_world_path).convert("RGB")

    def floor_crop_box(im: Image.Image, pad_px: int = 24) -> Tuple[int, int, int, int]:
        arr = np.array(im, dtype=np.int16)
        # Observed floor differs clearly from dark slate background (20,25,34) & grid (52,66,86)
        fg = (np.abs(arr[:, :, 0] - 20) > 45) | (np.abs(arr[:, :, 1] - 25) > 45) | (np.abs(arr[:, :, 2] - 34) > 48)
        # Exclude isolated thin trajectory/grid lines via simple row/col count threshold
        ys = np.where(fg.sum(axis=1) > 25)[0]
        xs = np.where(fg.sum(axis=0) > 25)[0]
        if len(xs) == 0 or len(ys) == 0:
            return (0, 0, im.width, im.height)
        return (
            max(0, int(xs.min()) - pad_px),
            max(0, int(ys.min()) - pad_px),
            min(im.width, int(xs.max()) + pad_px),
            min(im.height, int(ys.max()) + pad_px),
        )

    b_box = floor_crop_box(base_w_im, pad_px=24)
    s_box = floor_crop_box(sharp_w_im, pad_px=40)
    b_crop = base_w_im.crop(b_box)
    s_crop = sharp_w_im.crop(s_box)

    # Apples-to-apples Laplacian variance on identical pixel dimensions (match sharp crop down to baseline crop size)
    s_matched = s_crop.resize(b_crop.size, Image.BICUBIC)

    def lap_sharpness(im: Image.Image) -> float:
        arr = np.array(im, dtype=np.float32)
        gray = 0.299 * arr[:, :, 0] + 0.587 * arr[:, :, 1] + 0.114 * arr[:, :, 2]
        fg = (np.abs(arr[:, :, 0] - 20.0) > 45.0) | (np.abs(arr[:, :, 1] - 25.0) > 45.0)
        # Erode 2px inward so dark background edges don't inflate score
        from scipy.ndimage import binary_erosion
        fg_in = binary_erosion(fg, iterations=2)
        if int(fg_in.sum()) < 200:
            fg_in = fg
        lp = laplace(gray)
        return float(np.var(lp[fg_in]))

    sharp_before = lap_sharpness(b_crop)
    sharp_after = lap_sharpness(s_matched)
    ratio = sharp_after / max(sharp_before, 1e-6)
    print(f"[Compare] World BEV Laplacian sharpness (matched resolution): BEFORE={sharp_before:.2f}, AFTER={sharp_after:.2f} ({ratio:.2f}x)")

    target_h = 720
    b_vis = b_crop.resize((int(round(b_crop.width * target_h / b_crop.height)), target_h), Image.LANCZOS)
    s_vis = s_crop.resize((int(round(s_crop.width * target_h / s_crop.height)), target_h), Image.LANCZOS)

    font_hdr = get_font(16, bold=True)
    font_sub = get_font(15, bold=True)

    # Crop right-hand VAV views at 3 key rows (index 2=t~15.5s aisle, 4=t~34.6s reverse, 5=t~52.9s parked) from 03_vav_split_keyframes.png
    kf_rows = []
    if os.path.isfile(base_kf_path) and os.path.isfile(sharp_kf_path):
        bkf = Image.open(base_kf_path).convert("RGB")
        skf = Image.open(sharp_kf_path).convert("RGB")
        # Each panel in 03_vav_split_keyframes.png has panel_w=1280, panel_h=518, 4px gap, VAV on right [820..1280]
        panel_w = bkf.width
        panel_h = int(round(panel_w * 720 / 1780))
        vav_x0 = int(round(panel_w * 1140 / 1780))
        labels = ["t=15.5s (Aisle Turn)", "t=34.6s (Reversing Into Bay)", "t=52.9s (Parked 360 Surround)"]
        for r_idx, lbl in zip((2, 4, 5), labels):
            y0 = r_idx * (panel_h + 4)
            y1 = y0 + panel_h
            if y1 <= bkf.height and y1 <= skf.height:
                bv = bkf.crop((vav_x0, y0, panel_w, y1))
                sv = skf.crop((vav_x0, y0, panel_w, y1))
                kf_rows.append((bv, sv, lbl))

    col_w = max(b_vis.width, s_vis.width, 620)
    gap = 16
    hdr_h = 54
    kf_h = kf_rows[0][0].height if kf_rows else 0
    total_w = col_w * 2 + gap * 3
    total_h = hdr_h + target_h + gap + (len(kf_rows) * (kf_h + 36) if kf_rows else 0) + 16

    sheet = Image.new("RGB", (total_w, total_h), (14, 18, 25))
    d = ImageDraw.Draw(sheet)

    x_left = gap
    x_right = gap * 2 + col_w
    d.text((x_left, 14), f"BEFORE: EMA Blend + Fixed Lag (60 px/m)  |  Sharpness={sharp_before:.1f}", font=font_hdr, fill=(255, 190, 110))
    d.text((x_right, 14), f"AFTER: Lag-Jitter Sync + Sharp Overwrite (100 px/m)  |  Sharpness={sharp_after:.1f} ({ratio:.2f}x)", font=font_hdr, fill=(90, 240, 175))

    sheet.paste(b_vis, (x_left + (col_w - b_vis.width) // 2, hdr_h))
    sheet.paste(s_vis, (x_right + (col_w - s_vis.width) // 2, hdr_h))

    cur_y = hdr_h + target_h + gap
    for bv, sv, lbl in kf_rows:
        d.text((x_left, cur_y + 4), f"BEFORE — {lbl}", font=font_sub, fill=(220, 190, 145))
        d.text((x_right, cur_y + 4), f"AFTER — {lbl}", font=font_sub, fill=(140, 240, 195))
        cur_y += 30
        sheet.paste(bv, (x_left + (col_w - bv.width) // 2, cur_y))
        sheet.paste(sv, (x_right + (col_w - sv.width) // 2, cur_y))
        cur_y += bv.height + 6

    sheet.save(out_path)


def build_3way_comparison(ema_dir: str, sharp_dir: str, smooth_dir: str, out_path: str) -> None:
    """Create 3-way side-by-side comparison (EMA vs Hard Sharp vs Smooth Sigmoid) + apples-to-apples sharpness."""
    from scipy.ndimage import binary_erosion

    dirs = [ema_dir, sharp_dir, smooth_dir]
    w_ims = [Image.open(os.path.join(d, "02_world_mosaic_full.png")).convert("RGB") for d in dirs]

    def floor_crop_box(im: Image.Image, pad_px: int) -> Tuple[int, int, int, int]:
        arr = np.array(im, dtype=np.int16)
        fg = (np.abs(arr[:, :, 0] - 20) > 45) | (np.abs(arr[:, :, 1] - 25) > 45) | (np.abs(arr[:, :, 2] - 34) > 48)
        ys = np.where(fg.sum(axis=1) > 25)[0]
        xs = np.where(fg.sum(axis=0) > 25)[0]
        if len(xs) == 0 or len(ys) == 0:
            return (0, 0, im.width, im.height)
        return (
            max(0, int(xs.min()) - pad_px),
            max(0, int(ys.min()) - pad_px),
            min(im.width, int(xs.max()) + pad_px),
            min(im.height, int(ys.max()) + pad_px),
        )

    crops = [
        w_ims[0].crop(floor_crop_box(w_ims[0], 24)),
        w_ims[1].crop(floor_crop_box(w_ims[1], 40)),
        w_ims[2].crop(floor_crop_box(w_ims[2], 40)),
    ]

    def lap_sharpness(im: Image.Image) -> float:
        arr = np.array(im, dtype=np.float32)
        gray = 0.299 * arr[:, :, 0] + 0.587 * arr[:, :, 1] + 0.114 * arr[:, :, 2]
        fg = (np.abs(arr[:, :, 0] - 20.0) > 45.0) | (np.abs(arr[:, :, 1] - 25.0) > 45.0)
        fg_in = binary_erosion(fg, iterations=2)
        if int(fg_in.sum()) < 200:
            fg_in = fg
        return float(np.var(laplace(gray)[fg_in]))

    # Resize high-res sharp & smooth world crops down to EMA crop dimensions for apples-to-apples metric
    scores = [
        lap_sharpness(crops[0]),
        lap_sharpness(crops[1].resize(crops[0].size, Image.BICUBIC)),
        lap_sharpness(crops[2].resize(crops[0].size, Image.BICUBIC)),
    ]
    print(
        f"[Compare 3-way] Matched-resolution Laplacian sharpness: "
        f"EMA={scores[0]:.2f}, HardSharp={scores[1]:.2f} ({scores[1]/scores[0]:.2f}x), "
        f"SmoothSigmoid={scores[2]:.2f} ({scores[2]/scores[0]:.2f}x)"
    )

    target_h = 620
    vis_w = [c.resize((int(round(c.width * target_h / c.height)), target_h), Image.LANCZOS) for c in crops]

    kf_paths = [os.path.join(d, "03_vav_split_keyframes.png") for d in dirs]
    kf_rows = []
    if all(os.path.isfile(p) for p in kf_paths):
        kf_ims = [Image.open(p).convert("RGB") for p in kf_paths]
        panel_w = kf_ims[0].width
        panel_h = int(round(panel_w * 720 / 1780))
        vav_x0 = int(round(panel_w * 1140 / 1780))
        labels = ["t=15.5s (Aisle Turn)", "t=34.6s (Reversing Into Bay)", "t=52.9s (Parked 360 Surround)"]
        for r_idx, lbl in zip((2, 4, 5), labels):
            y0 = r_idx * (panel_h + 4)
            y1 = y0 + panel_h
            if all(y1 <= im.height for im in kf_ims):
                kf_rows.append(([im.crop((vav_x0, y0, panel_w, y1)) for im in kf_ims], lbl))

    col_w = max([v.width for v in vis_w] + [480])
    gap = 16
    hdr_h = 52
    kf_h = kf_rows[0][0][0].height if kf_rows else 0
    total_w = col_w * 3 + gap * 4
    total_h = hdr_h + target_h + gap + (len(kf_rows) * (kf_h + 36) if kf_rows else 0) + 16

    sheet = Image.new("RGB", (total_w, total_h), (14, 18, 25))
    d = ImageDraw.Draw(sheet)
    font_hdr = get_font(16, bold=True)
    font_sub = get_font(15, bold=True)

    titles = [
        (f"1) EMA Blend (Blurry)  |  Sharp={scores[0]:.1f}", (255, 190, 110)),
        (f"2) Hard Sharp (Jagged)  |  Sharp={scores[1]:.1f} ({scores[1]/scores[0]:.2f}x)", (255, 140, 140)),
        (f"3) Smooth Sigmoid (Balanced)  |  Sharp={scores[2]:.1f} ({scores[2]/scores[0]:.2f}x)", (90, 240, 175)),
    ]
    xs = [gap + i * (col_w + gap) for i in range(3)]
    for i in range(3):
        d.text((xs[i], 15), titles[i][0], font=font_hdr, fill=titles[i][1])
        sheet.paste(vis_w[i], (xs[i] + (col_w - vis_w[i].width) // 2, hdr_h))

    cur_y = hdr_h + target_h + gap
    for row_ims, lbl in kf_rows:
        for i, col_lbl in enumerate(["EMA", "Hard Sharp", "Smooth Sigmoid"]):
            d.text((xs[i], cur_y + 4), f"{col_lbl} — {lbl}", font=font_sub, fill=titles[i][1])
        cur_y += 30
        for i in range(3):
            sheet.paste(row_ims[i], (xs[i] + (col_w - row_ims[i].width) // 2, cur_y))
        cur_y += row_ims[0].height + 6

    sheet.save(out_path)


def main() -> None:
    ap = argparse.ArgumentParser(description="Build offline Virtual Around View BEV prototype from vav-probe session")
    ap.add_argument("--session", default=DEFAULT_SESSION, help="Read-only path to session directory")
    ap.add_argument("--out", default=DEFAULT_OUT, help="Output directory under workspace")
    ap.add_argument("--apk", default=DEFAULT_APK, help="Path to HKMC_RearCamera.apk for car sprite")
    ap.add_argument("--mode", choices=("smooth", "sharp", "ema"), default="smooth", help="Fusion & sync mode")
    ap.add_argument("--ppm", type=float, default=None, help="World mosaic resolution in px/m (default 100 for smooth/sharp, 60 for ema)")
    ap.add_argument("--compare-baseline", default=None, help="Optional baseline output dir to write 05_before_vs_after_sharpness.png")
    ap.add_argument("--compare-3way", nargs=2, metavar=("EMA_DIR", "SHARP_DIR"), default=None, help="Write 06_3way_comparison.png comparing ema, sharp, and current smooth outputs")
    ap.add_argument("--optimize", action="store_true", help="Re-run Powell refinement on session frames")
    ap.add_argument("--skip-gif", action="store_true", help="Skip animated GIF output")
    args = ap.parse_args()

    px_per_m = args.ppm if args.ppm is not None else (60.0 if args.mode == "ema" else 100.0)

    os.makedirs(args.out, exist_ok=True)
    frames_csv = os.path.join(args.session, "frames.csv")
    with open(frames_csv, "r", newline="", encoding="utf-8") as f:
        frames_meta = list(csv.DictReader(f))
    if not frames_meta:
        raise RuntimeError(f"No frames in {frames_csv}")

    print(f"[1/5] Loading odometry from {args.session}...")
    odom = load_odometry(args.session)
    print(
        f"      Telemetry samples={len(odom.ts_ms)}, total_dist={odom.cum_dist_m[-1]:.2f} m, "
        f"end=({odom.xs[-1]:+.3f} m, {odom.ys[-1]:+.3f} m, {math.degrees(odom.psis[-1]):+.2f} deg)"
    )

    cal = CameraCalibration()
    if args.optimize:
        print("[2/5] Optimizing camera calibration (Powell)...")
        cal = refine_calibration(cal, odom, frames_meta, args.session)
    else:
        print("[2/5] Using calibrated Niro EV RVM Kannala-Brandt parameters...")

    cal_path = os.path.join(args.out, "calibration.json")
    with open(cal_path, "w", encoding="utf-8") as f:
        json.dump(asdict(cal), f, indent=2)

    print("[3/5] Generating calibration & masking diagnostic sheet...")
    build_calibration_check(
        args.session, frames_meta, odom, cal, os.path.join(args.out, "01_calibration_check.png")
    )

    if args.mode in ("smooth", "sharp"):
        print("[3b]  Recovering per-frame monotonic capture timestamps (lag-jitter sync)...")
        t_stars, is_stale, pair_nccs = align_frame_timestamps(args.session, frames_meta, odom, cal)
        print(
            f"      Sync mean NCC={np.mean(pair_nccs):.4f}, median={np.median(pair_nccs):.4f}, "
            f"stale_frames={sum(1 for s in is_stale if s)}/{len(is_stale)}"
        )
    else:
        t_stars = [max(0.0, float(int(m["t_ms"])) - cal.lag_ms) for m in frames_meta]
        is_stale = [False] * len(frames_meta)

    # Determine world canvas bounds padded by +-4.8 m around trajectory
    pad = 4.8
    mosaic = BevMosaic(
        x_min=float(odom.xs.min() - pad),
        x_max=float(odom.xs.max() + pad),
        y_min=float(odom.ys.min() - pad),
        y_max=float(odom.ys.max() + pad),
        px_per_m=px_per_m,
        mode=args.mode,
    )
    print(f"[4/5] Running causal BEV temporal mosaicing ({args.mode}) on {len(frames_meta)} frames "
          f"(world canvas {mosaic.w}x{mosaic.h} @ {mosaic.px_per_m:.0f} px/m)...")

    car_sprite, car_shadow = load_car_sprite(args.apk, px_per_m=80.0)
    ego_renderer = EgoViewportRenderer(car_sprite, car_shadow)
    font_hud = get_font(16, bold=True)
    font_small = get_font(14, bold=False)

    last_fused_pose: Optional[Tuple[float, float, float]] = None
    fused_count = 0
    traj_pts: List[Tuple[float, float]] = []

    key_targets = [0, 15, 28, 45, 65, 85, len(frames_meta) - 1]
    key_targets_set = set(i for i in key_targets if 0 <= i < len(frames_meta))
    key_panels: Dict[int, Image.Image] = {}

    gif_frames: List[Image.Image] = []
    gif_times: List[int] = []

    if args.mode == "smooth":
        move_thr_m, yaw_thr_deg, mode_tag, sharpen_pct = 0.06, 1.2, "SMOOTH VAV", 30
    elif args.mode == "sharp":
        move_thr_m, yaw_thr_deg, mode_tag, sharpen_pct = 0.08, 1.5, "SHARP VAV", 45
    else:
        move_thr_m, yaw_thr_deg, mode_tag, sharpen_pct = 0.04, 0.8, "EMA VAV", 0

    for idx, meta in enumerate(frames_meta):
        t_ms = int(meta["t_ms"])
        t_pose = t_stars[idx]
        x, y, psi, sas_deg, gear, spd_kph, dist_m = odom.state_at(t_pose)
        pose = (x, y, psi)
        traj_pts.append((x, y))

        im_path = os.path.join(args.session, "frames", meta["file_name"])
        im_rgb = np.array(Image.open(im_path))

        should_fuse = False
        if idx == 0 or idx == len(frames_meta) - 1 or last_fused_pose is None:
            should_fuse = True
        elif not is_stale[idx]:
            d_move = math.hypot(x - last_fused_pose[0], y - last_fused_pose[1])
            d_yaw = abs(math.degrees(psi - last_fused_pose[2]))
            if d_move >= move_thr_m or d_yaw >= yaw_thr_deg:
                should_fuse = True

        if should_fuse:
            hv, sw, gf, inpainted = build_frame_valid_mask(im_rgb)
            n_pix, _gain = mosaic.fuse_frame(inpainted, hv, sw, gf, pose, cal, frame_idx=idx)
            if n_pix > 0:
                last_fused_pose = pose
                fused_count += 1

        # Render causal ego-centric BEV using mosaic accumulated strictly up to frame idx!
        need_render = (idx in key_targets_set) or (not args.skip_gif and (idx <= 90 or idx == len(frames_meta) - 1))
        if need_render:
            vav_im = ego_renderer.render(mosaic, pose, sas_deg, gear, sharpen_percent=sharpen_pct)
            split_im = compose_split_frame(
                im_rgb, vav_im, t_ms, gear, spd_kph, sas_deg, dist_m, fused_count, font_hud, font_small, mode_tag=mode_tag
            )
            if idx in key_targets_set:
                key_panels[idx] = split_im
            if not args.skip_gif and (idx <= 90 or idx == len(frames_meta) - 1):
                gif_frames.append(split_im.resize((890, 360), Image.BILINEAR))
                gif_times.append(t_ms)

    print(f"      Fused {fused_count}/{len(frames_meta)} motion-gated keyframes.")

    # Save 02_world_mosaic_full.png
    world_im = mosaic.to_image(trajectory=traj_pts)
    world_out = os.path.join(args.out, "02_world_mosaic_full.png")
    world_im.save(world_out)

    # Save 03_vav_split_keyframes.png (vertical stack of 6 causal keyframes: pull-out -> aisle -> back-in -> parked)
    chosen = [i for i in (0, 15, 28, 45, 65, len(frames_meta) - 1) if i in key_panels]
    panel_w, panel_h = 1280, int(round(1280 * 720 / 1780))
    grid_sheet = Image.new("RGB", (panel_w, panel_h * len(chosen) + 4 * max(0, len(chosen) - 1)), (12, 16, 22))
    for row_i, k_idx in enumerate(chosen):
        p_im = key_panels[k_idx].resize((panel_w, panel_h), Image.LANCZOS)
        grid_sheet.paste(p_im, (0, row_i * (panel_h + 4)))
    kf_out = os.path.join(args.out, "03_vav_split_keyframes.png")
    grid_sheet.save(kf_out)

    # Save 04_vav_demo.gif
    gif_out = os.path.join(args.out, "04_vav_demo.gif")
    if not args.skip_gif and gif_frames:
        print(f"[5/5] Encoding {len(gif_frames)}-frame animated GIF ({gif_out})...")
        durations = []
        for i in range(len(gif_times)):
            if i + 1 < len(gif_times):
                dt = gif_times[i + 1] - gif_times[i]
                durations.append(int(max(80, min(350, dt))))
            else:
                durations.append(1200)
        pal_frames = [fr.convert("P", palette=Image.ADAPTIVE, colors=192) for fr in gif_frames]
        pal_frames[0].save(
            gif_out,
            save_all=True,
            append_images=pal_frames[1:],
            duration=durations,
            loop=0,
            optimize=True,
        )
    else:
        print("[5/5] GIF encoding skipped.")

    comp_out = None
    if args.compare_baseline:
        comp_out = os.path.join(args.compare_baseline, "05_before_vs_after_sharpness.png")
        build_before_after_comparison(args.compare_baseline, args.out, comp_out)

    comp3_out = None
    if args.compare_3way:
        ema_dir, sharp_dir = args.compare_3way
        comp3_out = os.path.join(ema_dir, "06_3way_comparison.png")
        build_3way_comparison(ema_dir, sharp_dir, args.out, comp3_out)

    print("Done. Outputs:")
    out_list = [cal_path, os.path.join(args.out, "01_calibration_check.png"), world_out, kf_out, gif_out]
    if comp_out:
        out_list.append(comp_out)
    if comp3_out:
        out_list.append(comp3_out)
    for p in out_list:
        if os.path.exists(p):
            print(f"  {p} ({os.path.getsize(p) / 1024.0:.1f} KB)")


if __name__ == "__main__":
    main()
