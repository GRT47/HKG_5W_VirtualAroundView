#!/usr/bin/env python3
"""
PC Interactive WebGL2 Calibration Studio for HKG Virtual Around View (vav-probe v0.5.17+).

Features:
  1. Single-frame real-time 60fps WebGL2 optical eye-calibration:
     - Adjust pitch, yaw, roll, cam_z, cam_x, fx, fy, k1, k2, cx, cy, min_v_px, bumper curve
     - Live 2.50 m parallel stall rails, 1 m metric grid, car footprint, Before/After curtain
     - Interactive click-to-pin ground points + scipy Levenberg-Marquardt Auto-Fit
  2. Real-car HSCAN session replay (frames + telemetry.csv):
     - Client-side 4-wheel Ackermann odometry re-integration + 1024x1024 depth-protected WebGL2 FBO
  3. Buildless export/import of `cal_override.json` matching Java `CalibrationOverride.java`.

Read-only on all USB drives; writes only on explicit Download or /api/save_local.
"""

import argparse
import base64
import csv
import datetime
import glob
import http.server
import io
import json
import math
import os
import re
import socketserver
import threading
import time
import urllib.parse
import uuid
import webbrowser
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from PIL import Image
from scipy.optimize import least_squares, minimize

try:
    import av  # Optional: enables .mp4 frame extraction when uploading video files
except ImportError:
    av = None

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_SAVE_PATH = os.path.join(REPO_ROOT, "out", "cal_override.json")

# Exact 1:1 mirror of VehicleProfile.java (v0.5.17)
PROFILES: Dict[str, Dict[str, Any]] = {
    "de22ev": {
        "profile_id": "de22ev",
        "display_name": "Kia Niro EV (DE22EV / tcc897x)",
        "fx": 436.2100,
        "fy": 346.2000,
        "k1": 0.1339,
        "k2": 0.0685,
        "cx": 635.5000,
        "cy": 405.9306,
        "pitch_deg": 41.4400,
        "roll_deg": -0.7787,
        "yaw_deg": 1.7000,
        "cam_z": 0.9600,
        "cam_x": -0.7600,
        "min_v_px": 285.0,
        "bumper_v_edge": 620.0,
        "bumper_v_arch": 22.0,
        "wheelbase_m": 2.700,
        "track_m": 1.565,
        "rear_track_m": 1.580,
        "effective_rear_track_m": 1.515,
        "rear_overhang_m": 0.855,
        "front_overhang_m": 0.820,
        "width_mirrors_m": 1.940,
        "default_steer_ratio": 13.3,
        "default_pitch_trim": 2.0,
        "default_yaw_trim": -2.0,
    },
    "ikpe2": {
        "profile_id": "ikpe2",
        "display_name": "Genesis G70 (IKPE2 / tcc803x)",
        "fx": 400.0000,
        "fy": 285.0000,
        "k1": 0.0200,
        "k2": 0.1200,
        "cx": 640.0000,
        "cy": 380.0000,
        "pitch_deg": 16.0000,
        "roll_deg": 0.0000,
        "yaw_deg": 2.0000,
        "cam_z": 0.6800,
        "cam_x": -1.0550,
        "min_v_px": 340.0,
        "bumper_v_edge": 620.0,
        "bumper_v_arch": 22.0,
        "wheelbase_m": 2.835,
        "track_m": 1.596,
        "rear_track_m": 1.604,
        "effective_rear_track_m": 1.560,
        "rear_overhang_m": 1.045,
        "front_overhang_m": 0.805,
        "width_mirrors_m": 2.050,
        "default_steer_ratio": 12.8,
        "default_pitch_trim": 2.0,
        "default_yaw_trim": -2.0,
    },
}

# CN7 uses the IKPE2 bus and provisional optics, but has its own calibration and 16" geometry.
PROFILES["cn7"] = dict(PROFILES["ikpe2"], profile_id="cn7",
                       display_name="Hyundai Avante CN7 (2020 / tcc897x)",
                       wheelbase_m=2.720, track_m=1.585, rear_track_m=1.596)

OPT_BOUNDS: Dict[str, Tuple[float, float]] = {
    "fx": (150.0, 1600.0),
    "fy": (150.0, 1600.0),
    "k1": (-0.6, 0.6),
    "k2": (-0.6, 0.6),
    "cx": (200.0, 1080.0),
    "cy": (120.0, 600.0),
    "pitch_deg": (3.0, 70.0),
    "roll_deg": (-15.0, 15.0),
    "yaw_deg": (-20.0, 20.0),
    "cam_z": (0.30, 2.20),
    "cam_x": (-2.20, -0.20),
}

CLI_SEED_SESSIONS: List[str] = []
CLI_SEED_IMAGES: List[str] = []
CLI_SEED_VAV_ROOTS: List[str] = []

UPLOADED_MP4_CACHE: Dict[str, Dict[str, Any]] = {}
MP4_SESSION_CACHE: Dict[str, Dict[str, Any]] = {}
ACTIVE_SESSION_CACHE: Dict[str, Dict[str, Any]] = {}
CACHE_LOCK = threading.Lock()


def project_ground_to_image_pts(
    d_beh: np.ndarray,
    y_veh: np.ndarray,
    p: Dict[str, float],
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Exact Kannala-Brandt projection matching VavCalibration.projectGroundToImage."""
    dx = np.asarray(d_beh, dtype=np.float64)
    dy = -np.asarray(y_veh, dtype=np.float64)
    dz = float(p["cam_z"])

    yaw = math.radians(float(p["yaw_deg"]))
    pitch = math.radians(float(p["pitch_deg"]))
    roll = math.radians(float(p["roll_deg"]))

    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)

    pf = dx * cy + dy * sy
    pr = -dx * sy + dy * cy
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
    thd = th * (1.0 + float(p["k1"]) * t2 + float(p["k2"]) * t2 * t2)
    sc = np.where(r > 1e-8, thd / np.maximum(r, 1e-8), 1.0)

    u = float(p["cx"]) + float(p["fx"]) * sc * xn
    v = float(p["cy"]) + float(p["fy"]) * sc * yn
    return u, v, valid


def unproject_image_to_ground_pts(
    u_px: np.ndarray,
    v_px: np.ndarray,
    p: Dict[str, float],
) -> Tuple[np.ndarray, np.ndarray]:
    """Exact numerical inverse of project_ground_to_image_pts onto the z=0 ground plane."""
    xnd = (np.asarray(u_px, dtype=np.float64) - float(p["cx"])) / float(p["fx"])
    ynd = (np.asarray(v_px, dtype=np.float64) - float(p["cy"])) / float(p["fy"])
    thd = np.hypot(xnd, ynd)
    k1 = float(p["k1"])
    k2 = float(p["k2"])
    th = thd.copy()
    for _ in range(6):
        t2 = th * th
        f = th * (1.0 + k1 * t2 + k2 * t2 * t2) - thd
        df = 1.0 + 3.0 * k1 * t2 + 5.0 * k2 * t2 * t2
        th = th - f / np.maximum(df, 1e-4)

    r = np.tan(np.clip(th, 0.0, 1.48))
    sc = np.where(thd > 1e-8, r / np.maximum(thd, 1e-8), 1.0)
    xc2 = xnd * sc
    yc2 = ynd * sc

    roll = math.radians(float(p["roll_deg"]))
    cr, sr = math.cos(roll), math.sin(roll)
    xc = xc2 * cr + yc2 * sr
    yc = -xc2 * sr + yc2 * cr
    zc = np.ones_like(xc)

    pitch = math.radians(float(p["pitch_deg"]))
    cp, sp = math.cos(pitch), math.sin(pitch)
    pf = zc * cp - yc * sp
    pd = zc * sp + yc * cp
    pr = xc

    t_scale = float(p["cam_z"]) / np.maximum(pd, 1e-4)
    pf *= t_scale
    pr *= t_scale

    yaw = math.radians(float(p["yaw_deg"]))
    cy, sy = math.cos(yaw), math.sin(yaw)
    dx = pf * cy - pr * sy
    dy = pf * sy + pr * cy
    return dx, -dy


def auto_fit_calibration(
    points: List[Dict[str, float]],
    init_params: Dict[str, Any],
    free_keys: List[str],
) -> Dict[str, Any]:
    """Levenberg-Marquardt / TRF fit of selected Kannala-Brandt parameters to clicked ground points."""
    if len(points) < 3:
        raise ValueError("Auto-Fit requires at least 3 pinned control points")

    keys = [k for k in free_keys if k in OPT_BOUNDS]
    if not keys:
        raise ValueError("No optimizable parameters unlocked")

    p = dict(init_params)
    # Apply interactive trims into base pitch/yaw before optimizing, then restore them on output
    orig_pt = float(p.get("pitch_trim", 0.0))
    orig_yt = float(p.get("yaw_trim", 0.0))
    p["pitch_deg"] = float(p.get("pitch_deg", 40.5)) + orig_pt
    p["yaw_deg"] = float(p.get("yaw_deg", 1.7)) + orig_yt

    d_beh = np.array([float(pt["d_beh"]) for pt in points], dtype=np.float64)
    y_veh = np.array([float(pt["y_veh"]) for pt in points], dtype=np.float64)
    u_obs = np.array([float(pt["u"]) for pt in points], dtype=np.float64)
    v_obs = np.array([float(pt["v"]) for pt in points], dtype=np.float64)

    x0 = np.array([float(p[k]) for k in keys], dtype=np.float64)
    lo = np.array([OPT_BOUNDS[k][0] for k in keys], dtype=np.float64)
    hi = np.array([OPT_BOUNDS[k][1] for k in keys], dtype=np.float64)
    x0 = np.clip(x0, lo, hi)

    def resid(vec: np.ndarray) -> np.ndarray:
        cur = dict(p)
        for idx, k in enumerate(keys):
            cur[k] = float(vec[idx])
        u_p, v_p, valid = project_ground_to_image_pts(d_beh, y_veh, cur)
        pen = np.where(valid, 0.0, 2000.0)
        return np.concatenate([(u_p - u_obs) + pen, (v_p - v_obs) + pen])

    res = least_squares(resid, x0, bounds=(lo, hi), method="trf", max_nfev=350)
    out = dict(p)
    for idx, k in enumerate(keys):
        out[k] = round(float(res.x[idx]), 4)

    u_f, v_f, _ = project_ground_to_image_pts(d_beh, y_veh, out)
    per_err = np.hypot(u_f - u_obs, v_f - v_obs)
    rmse = float(np.sqrt(np.mean(per_err * per_err)))
    if "pitch_deg" in keys:
        out["pitch_deg"] = round(float(out["pitch_deg"]) - orig_pt, 4)
    if "yaw_deg" in keys:
        out["yaw_deg"] = round(float(out["yaw_deg"]) - orig_yt, 4)
    out["pitch_trim"] = orig_pt
    out["yaw_trim"] = orig_yt
    return {
        "params": out,
        "rmse_px": round(rmse, 3),
        "per_point_err_px": [round(float(e), 2) for e in per_err],
        "nfev": int(res.nfev),
    }


def decode_yuy2_720x480(raw: bytes) -> Image.Image:
    """Decode raw YUY2 720x480 (691,200 bytes) saved by dump_raw_frames into 1280x720 RGB Image."""
    w, h = 720, 480
    arr = np.frombuffer(raw[: w * h * 2], dtype=np.uint8).reshape(h, w // 2, 4).astype(np.float32)
    y0 = arr[:, :, 0]
    u = arr[:, :, 1] - 128.0
    y1 = arr[:, :, 2]
    v = arr[:, :, 3] - 128.0
    y = np.empty((h, w), dtype=np.float32)
    y[:, 0::2] = y0
    y[:, 1::2] = y1
    u_full = np.repeat(u, 2, axis=1)
    v_full = np.repeat(v, 2, axis=1)
    r = y + 1.402 * v_full
    g = y - 0.344136 * u_full - 0.714136 * v_full
    b = y + 1.772 * u_full
    rgb = np.clip(np.stack([r, g, b], axis=-1), 0.0, 255.0).astype(np.uint8)
    return Image.fromarray(rgb).resize((1280, 720), Image.BILINEAR)


def restore_vav_left_camera(
    im: Image.Image,
    auto_split_crop: bool = True,
    target_size: Tuple[int, int] = (1280, 720),
) -> Tuple[Image.Image, int, int, bool]:
    """
    Restore VAV split-screen recordings (e.g. 512x192, 480x192, 640x256, 1780x720) back to
    the canonical 1280x720 rear-camera coordinate frame (returned scaled to target_size for speed).
    """
    w, h = im.size
    tw, th = target_size
    if auto_split_crop and h > 0 and (float(w) / float(h)) >= 2.15:
        if w in (1780, 1920) and h == 720:
            vav_w = 640
        else:
            vav_w = min(w // 2, max(120, int(round(h * (640.0 / 720.0)))))
        live_w = max(1, w - vav_w)
        crop_span = min(1.0, (live_w * (720.0 / max(1, h))) / 1280.0)
        dst_w = max(1, min(1280, int(round(1280.0 * crop_span))))
        x0 = (1280 - dst_w) // 2
        u_min = max(24, x0 + 6)
        u_max = min(1255, x0 + dst_w - 6)

        left_crop = im.crop((0, 0, live_w, h))
        dst_w_out = max(1, min(tw, int(round(tw * (dst_w / 1280.0)))))
        x0_out = (tw - dst_w_out) // 2
        scaled = left_crop.resize((dst_w_out, th), getattr(Image, "Resampling", Image).LANCZOS)
        if dst_w_out == tw and x0_out == 0:
            return scaled, u_min, u_max, True
        canvas = Image.new("RGB", (tw, th), (0, 0, 0))
        canvas.paste(scaled, (x0_out, 0))
        return canvas, u_min, u_max, True
    if (w, h) != (tw, th):
        im = im.resize((tw, th), getattr(Image, "Resampling", Image).LANCZOS)
    return im, 24, 1255, False


def _decode_mp4_frame_at(raw_mp4: bytes, t_sec: Optional[float]) -> Tuple[Image.Image, int, int, float, float]:
    """Decode one frame from MP4 bytes at t_sec (or midpoint if None)."""
    if av is None:
        raise RuntimeError("PyAV (av) is not installed; upload a JPG/PNG frame instead")
    bio = io.BytesIO(raw_mp4)
    with av.open(bio) as container:
        vs = container.streams.video[0]
        dur = float(container.duration) / 1e6 if container.duration else 10.0
        target = float(t_sec) if t_sec is not None else 0.5 * dur
        target = max(0.0, min(dur, target))
        tb = float(vs.time_base)
        chosen = None
        chosen_t = 0.0
        if target > 0.5:
            try:
                container.seek(max(0, int((target - 0.5) * 1e6)))
            except Exception:
                pass
        for f in container.decode(video=0):
            t = float(f.pts * tb) if f.pts is not None else 0.0
            chosen = f
            chosen_t = t
            if t >= target:
                break
        if chosen is None:
            bio.seek(0)
            with av.open(bio) as c2:
                for f in c2.decode(video=0):
                    chosen = f
                    chosen_t = float(f.pts * tb) if f.pts is not None else 0.0
                    break
        if chosen is None:
            raise RuntimeError("No video frame decoded")
        im = chosen.to_image().convert("RGB")
        ow, oh = im.size
        return im, ow, oh, dur, chosen_t


def _pil_to_jpeg_data_url(im: Image.Image, quality: int = 92) -> str:
    out_buf = io.BytesIO()
    im.save(out_buf, format="JPEG", quality=quality)
    b64 = base64.b64encode(out_buf.getvalue()).decode("ascii")
    return f"data:image/jpeg;base64,{b64}"


def decode_uploaded_image(
    raw: bytes,
    filename: str,
    t_sec: Optional[float] = None,
    auto_split_crop: bool = True,
) -> Dict[str, Any]:
    """Normalize uploaded JPG/PNG/BMP, YUY2 720x480 BIN, or MP4 frame to 1280x720 JPEG payload."""
    ext = os.path.splitext(filename.lower())[1]
    if ext == ".bin" and len(raw) >= 720 * 480 * 2:
        im = decode_yuy2_720x480(raw)
        return {
            "data_url": _pil_to_jpeg_data_url(im),
            "orig_w": 720,
            "orig_h": 480,
            "source_name": filename,
            "valid_u_min": 24,
            "valid_u_max": 1255,
            "is_split": False,
            "is_video": False,
        }
    if ext in (".mp4", ".mov", ".mkv", ".avi"):
        im, ow, oh, dur, actual_t = _decode_mp4_frame_at(raw, t_sec)
        im_out, u_min, u_max, is_split = restore_vav_left_camera(im, auto_split_crop=auto_split_crop)
        vid = uuid.uuid4().hex[:12]
        with CACHE_LOCK:
            UPLOADED_MP4_CACHE.clear()
            UPLOADED_MP4_CACHE[vid] = {
                "name": filename,
                "bytes": raw,
                "orig_w": ow,
                "orig_h": oh,
                "duration_sec": dur,
            }
        return {
            "data_url": _pil_to_jpeg_data_url(im_out),
            "orig_w": ow,
            "orig_h": oh,
            "source_name": filename,
            "valid_u_min": u_min,
            "valid_u_max": u_max,
            "is_split": is_split,
            "is_video": True,
            "video_id": vid,
            "duration_sec": round(dur, 3),
            "t_sec": round(actual_t, 3),
        }

    im = Image.open(io.BytesIO(raw)).convert("RGB")
    ow, oh = im.size
    im_out, u_min, u_max, is_split = restore_vav_left_camera(im, auto_split_crop=auto_split_crop)
    return {
        "data_url": _pil_to_jpeg_data_url(im_out),
        "orig_w": ow,
        "orig_h": oh,
        "source_name": filename,
        "valid_u_min": u_min,
        "valid_u_max": u_max,
        "is_split": is_split,
        "is_video": False,
    }


def parse_report_rec_offset_ms(report_text: str, mp4_basename: str = "") -> Optional[int]:
    """Extract `[+ NNN ms] vav_rec start file=...` from probe_report.txt."""
    for line in report_text.splitlines():
        m = re.search(r"\[\+\s*(\d+)\s*ms\]\s*vav_rec start file=([^\s]+)", line)
        if m:
            if not mp4_basename or m.group(2) == mp4_basename:
                return int(m.group(1))
    return None


def _parse_stamp_ms(pat: str, text: str) -> Optional[int]:
    m = re.search(pat, text)
    if not m:
        return None
    d, hms, ms = m.group(1), m.group(2), m.group(3)
    dt = datetime.datetime.strptime(d + hms, "%Y%m%d%H%M%S")
    return int(dt.timestamp() * 1000) + int(ms)


def pair_mp4_recordings_in_root(vav_root: str) -> List[Dict[str, Any]]:
    """Pair VAV_PROBE/recordings/*.mp4 with matching VAV_PROBE/session-*/telemetry.csv read-only."""
    rec_dir = os.path.join(vav_root, "recordings")
    if not os.path.isdir(rec_dir):
        return []
    mp4s = sorted(glob.glob(os.path.join(rec_dir, "*.mp4")))
    if not mp4s:
        return []
    sess_dirs = sorted(p for p in glob.glob(os.path.join(vav_root, "session-*")) if os.path.isdir(p))
    if not sess_dirs:
        return []

    report_index: Dict[str, Tuple[str, int]] = {}
    sess_stamps: List[Tuple[str, int]] = []
    for sd in sess_dirs:
        if not os.path.isfile(os.path.join(sd, "telemetry.csv")):
            continue
        rep = os.path.join(sd, "probe_report.txt")
        if os.path.isfile(rep):
            try:
                with open(rep, "r", encoding="utf-8", errors="replace") as rf:
                    for line in rf:
                        m = re.search(r"\[\+\s*(\d+)\s*ms\]\s*vav_rec start file=([^\s]+)", line)
                        if m:
                            report_index[m.group(2)] = (sd, int(m.group(1)))
            except OSError:
                pass
        st = _parse_stamp_ms(r"session-(\d{8})-(\d{6})-(\d{3})", os.path.basename(sd))
        if st is not None:
            sess_stamps.append((sd, st))

    pairs: List[Dict[str, Any]] = []
    for mp4_path in mp4s:
        base = os.path.basename(mp4_path)
        sz = os.path.getsize(mp4_path)
        matched_sd: Optional[str] = None
        offset_ms = 350
        src = "ts"
        if base in report_index:
            matched_sd, offset_ms = report_index[base]
            src = "report"
        else:
            mst = _parse_stamp_ms(r"vav_(\d{8})_(\d{6})_(\d{3})", base)
            if mst is not None:
                best_diff = 999999
                for sd, sst in sess_stamps:
                    diff = mst - sst
                    if 0 <= diff <= 5000 and diff < best_diff:
                        best_diff = diff
                        matched_sd = sd
                        offset_ms = diff
        if matched_sd:
            pairs.append({
                "mp4_path": os.path.abspath(mp4_path),
                "session_dir": os.path.abspath(matched_sd),
                "rec_offset_ms": int(offset_ms),
                "mp4_bytes": sz,
                "label": f"{base} ({sz // 1024} KB) ↔ {os.path.basename(matched_sd)} [+{offset_ms}ms {src}]",
            })
    return pairs


def scan_local_assets() -> Dict[str, Any]:
    """Read-only discovery of sessions, MP4+CAN pairs, and sample images."""
    sessions: List[Dict[str, Any]] = []
    mp4_sessions: List[Dict[str, Any]] = []
    seen_dirs = set()
    seen_mp4s = set()

    vav_roots: List[str] = list(CLI_SEED_VAV_ROOTS) + [
        r"I:\VAV_PROBE",
        r"J:\VAV_PROBE",
    ]
    for sd in CLI_SEED_SESSIONS:
        par = os.path.dirname(os.path.abspath(sd))
        if os.path.isdir(par):
            vav_roots.append(par)

    seen_roots = set()
    for vr in vav_roots:
        avr = os.path.abspath(vr)
        if avr in seen_roots or not os.path.isdir(avr):
            continue
        seen_roots.add(avr)
        for pair in pair_mp4_recordings_in_root(avr):
            if pair["mp4_path"] not in seen_mp4s:
                seen_mp4s.add(pair["mp4_path"])
                mp4_sessions.append(pair)

    cand_roots = list(CLI_SEED_SESSIONS)
    for drv in list(seen_roots) + [os.path.join(REPO_ROOT, "out", "vav_demo")]:
        if os.path.isdir(drv):
            for pat in ("session-*", "*"):
                for p in glob.glob(os.path.join(drv, pat)):
                    if os.path.isdir(p):
                        cand_roots.append(p)

    for sdir in cand_roots:
        norm = os.path.abspath(sdir)
        if norm in seen_dirs or not os.path.isdir(norm):
            continue
        seen_dirs.add(norm)
        tel_ok = os.path.isfile(os.path.join(norm, "telemetry.csv"))
        fr_dir = os.path.join(norm, "frames") if os.path.isdir(os.path.join(norm, "frames")) else norm
        imgs = sorted(glob.glob(os.path.join(fr_dir, "f_*.jpg")) + glob.glob(os.path.join(fr_dir, "f_*.png")))
        if tel_ok and imgs:
            sessions.append({
                "dir": norm,
                "label": f"{os.path.basename(norm)} ({len(imgs)} frames)",
                "frame_count": len(imgs),
            })

    images: List[Dict[str, str]] = []
    img_cands: List[str] = list(CLI_SEED_IMAGES)
    for folder in (
        os.path.join(REPO_ROOT, "docs", "images"),
        os.path.join(REPO_ROOT, "out", "vav_demo"),
    ):
        if os.path.isdir(folder):
            for ext in ("*.jpg", "*.png"):
                img_cands.extend(sorted(glob.glob(os.path.join(folder, ext))))
    for s in sessions[:4]:
        fr_dir = os.path.join(s["dir"], "frames") if os.path.isdir(os.path.join(s["dir"], "frames")) else s["dir"]
        fr_imgs = sorted(glob.glob(os.path.join(fr_dir, "f_*.jpg")))
        if fr_imgs:
            img_cands.append(fr_imgs[min(len(fr_imgs) // 2, len(fr_imgs) - 1)])

    seen_imgs = set()
    for p in img_cands:
        ap = os.path.abspath(p)
        if ap in seen_imgs or not os.path.isfile(ap):
            continue
        seen_imgs.add(ap)
        images.append({
            "path": ap,
            "label": os.path.relpath(ap, REPO_ROOT) if ap.startswith(REPO_ROOT) else ap,
        })

    return {"sessions": sessions[:25], "mp4_sessions": mp4_sessions[:25], "images": images[:25]}


def read_session_report(sdir: str) -> str:
    try:
        with open(os.path.join(sdir, "probe_report.txt"), encoding="utf-8", errors="replace") as f:
            return f.read()
    except OSError:
        return ""


def parse_telemetry_csv(tel_text: str, report_text: str = "") -> Tuple[str, List[List[Any]]]:
    """Parse telemetry.csv text into (detected_profile, compact CAN record array)."""
    whl_counts = {"0x29": 0, "0x6E": 0}
    records: List[List[Any]] = []
    for row in csv.DictReader(io.StringIO(tel_text)):
        try:
            t_ms = int(float(row["t_ms"]))
        except (KeyError, ValueError, TypeError):
            continue
        fn_hex = (row.get("fn_hex") or "").strip().lower()
        if fn_hex in ("0x29", "0x6e"):
            try:
                rl = float(row["whl_rl"]) if row.get("whl_rl") else float("nan")
                rr = float(row["whl_rr"]) if row.get("whl_rr") else float("nan")
                fl = float(row["whl_fl"]) if row.get("whl_fl") else float("nan")
                fr = float(row["whl_fr"]) if row.get("whl_fr") else float("nan")
            except ValueError:
                continue
            if math.isnan(rl) or math.isnan(rr):
                continue
            if 0.0 <= rl <= 260.0 and 0.0 <= rr <= 260.0:
                whl_counts["0x6E" if fn_hex == "0x6e" else "0x29"] += 1
                records.append([
                    t_ms, 0,
                    round(fl, 3) if not math.isnan(fl) else None,
                    round(fr, 3) if not math.isnan(fr) else None,
                    round(rl, 3),
                    round(rr, 3),
                ])
        elif fn_hex in ("0x46", "0x53") and row.get("sas_deg"):
            try:
                records.append([t_ms, 1, round(float(row["sas_deg"]), 2)])
            except ValueError:
                pass
        elif fn_hex in ("0x21", "0x5e") and row.get("gear"):
            try:
                records.append([t_ms, 2, int(float(row["gear"]))])
            except ValueError:
                pass

    detected_profile = "ikpe2" if whl_counts["0x6E"] > whl_counts["0x29"] else "de22ev"
    if re.search(r"^(?:ro\.build\.product=CN7(?:\.|\s|$)|vehicle_profile=cn7\b)", report_text, re.I | re.M):
        detected_profile = "cn7"
    return detected_profile, records


def load_session_payload(session_dir: str) -> Dict[str, Any]:
    """Parse frames + frames.csv + telemetry.csv for client-side WebGL2 mosaic replay."""
    sdir = os.path.abspath(session_dir)
    if not os.path.isdir(sdir):
        raise ValueError(f"Session directory not found: {session_dir}")

    tel_path = os.path.join(sdir, "telemetry.csv")
    if not os.path.isfile(tel_path):
        raise ValueError(f"telemetry.csv missing in {sdir}")

    fr_root = os.path.join(sdir, "frames") if os.path.isdir(os.path.join(sdir, "frames")) else sdir
    frame_files = sorted(
        f for f in os.listdir(fr_root) if re.match(r"^f_[\w.-]+\.(jpg|jpeg|png)$", f, re.IGNORECASE)
    )
    if not frame_files:
        raise ValueError(f"No f_*.jpg frames found in {fr_root}")

    ts_by_name: Dict[str, int] = {}
    fcsv = os.path.join(sdir, "frames.csv")
    if os.path.isfile(fcsv):
        with open(fcsv, "r", encoding="utf-8", errors="replace") as f:
            for row in csv.DictReader(f):
                fn = row.get("file") or row.get("filename") or row.get("name") or ""
                tms = row.get("t_ms") or row.get("ts_ms") or row.get("timestamp_ms") or ""
                if fn and tms:
                    try:
                        ts_by_name[os.path.basename(fn)] = int(float(tms))
                    except ValueError:
                        pass

    frames_out: List[Dict[str, Any]] = []
    for name in frame_files:
        t_ms = ts_by_name.get(name)
        if t_ms is None:
            m = re.search(r"_(\d{4,})\.(?:jpg|jpeg|png)$", name, re.IGNORECASE)
            t_ms = int(m.group(1)) if m else len(frames_out) * 100
        q_dir = urllib.parse.quote(fr_root)
        q_name = urllib.parse.quote(name)
        frames_out.append({
            "name": name,
            "t_ms": t_ms,
            "url": f"/api/session_frame?dir={q_dir}&name={q_name}",
        })

    with open(tel_path, "r", encoding="utf-8", errors="replace") as f:
        tel_text = f.read()
    detected_profile, records = parse_telemetry_csv(tel_text, read_session_report(sdir))
    session_id = "dir_" + uuid.uuid4().hex[:12]
    with CACHE_LOCK:
        ACTIVE_SESSION_CACHE.clear()
        ACTIVE_SESSION_CACHE[session_id] = {
            "kind": "dir",
            "frame_paths": [os.path.join(fr_root, f["name"]) for f in frames_out],
            "frames_t_ms": [int(f["t_ms"]) for f in frames_out],
            "records": records,
            "valid_u_min": 24,
            "valid_u_max": 1255,
            "precomp": None,
        }
    return {
        "session_id": session_id,
        "session_dir": sdir,
        "detected_profile": detected_profile,
        "valid_u_min": 24,
        "valid_u_max": 1255,
        "is_split": False,
        "frames": frames_out,
        "records": records,
    }


def load_mp4_session_payload(
    mp4_source: Any,
    tel_text: str,
    rec_offset_ms: int,
    label: str,
    auto_split_crop: bool = True,
    max_frames: int = 360,
    report_text: str = "",
) -> Dict[str, Any]:
    """Decode MP4 frames, restore split left camera to 1280x720, and align with CAN telemetry."""
    if av is None:
        raise RuntimeError("PyAV (av) is not installed; cannot decode .mp4 sessions")

    detected_profile, records = parse_telemetry_csv(tel_text, report_text)
    if not records:
        raise ValueError("No valid CAN telemetry records parsed from telemetry.csv")

    src = io.BytesIO(mp4_source) if isinstance(mp4_source, (bytes, bytearray)) else mp4_source
    decoded_raw: List[Tuple[int, Image.Image]] = []
    with av.open(src) as container:
        vs = container.streams.video[0]
        tb = float(vs.time_base)
        for idx_f, f in enumerate(container.decode(video=0)):
            pts_ms = int(round(float(f.pts * tb) * 1000.0)) if f.pts is not None else idx_f * 100
            decoded_raw.append((pts_ms, f.to_image().convert("RGB")))

    if not decoded_raw:
        raise ValueError("No video frames decoded from MP4")

    if len(decoded_raw) > max_frames:
        picks = np.linspace(0, len(decoded_raw) - 1, max_frames, dtype=int)
        decoded_raw = [decoded_raw[int(i)] for i in picks]

    cache_id = uuid.uuid4().hex[:12]
    jpeg_list: List[bytes] = []
    frames_out: List[Dict[str, Any]] = []
    u_min, u_max, is_split = 24, 1255, False
    orig_w, orig_h = decoded_raw[0][1].size

    for i, (pts_ms, im) in enumerate(decoded_raw):
        restored, u_min, u_max, is_split = restore_vav_left_camera(
            im, auto_split_crop=auto_split_crop, target_size=(640, 360)
        )
        buf = io.BytesIO()
        restored.save(buf, format="JPEG", quality=92)
        jpeg_list.append(buf.getvalue())
        frames_out.append({
            "name": f"m_{i:04d}.jpg",
            "t_ms": int(rec_offset_ms) + pts_ms,
            "url": f"/api/mp4_frame?id={cache_id}&idx={i}",
        })

    with CACHE_LOCK:
        MP4_SESSION_CACHE.clear()
        MP4_SESSION_CACHE[cache_id] = {"jpegs": jpeg_list}
        ACTIVE_SESSION_CACHE.clear()
        ACTIVE_SESSION_CACHE[cache_id] = {
            "kind": "mp4",
            "jpegs": jpeg_list,
            "frames_t_ms": [int(f["t_ms"]) for f in frames_out],
            "records": records,
            "valid_u_min": int(u_min),
            "valid_u_max": int(u_max),
            "precomp": None,
        }

    return {
        "session_id": cache_id,
        "session_dir": label,
        "detected_profile": detected_profile,
        "rec_offset_ms": int(rec_offset_ms),
        "orig_w": orig_w,
        "orig_h": orig_h,
        "is_split": is_split,
        "valid_u_min": u_min,
        "valid_u_max": u_max,
        "frames": frames_out,
        "records": records,
    }


def _dilate_mask_2px(mask: np.ndarray) -> np.ndarray:
    """Fast 5x5 boolean box dilation matching JS/GLSL PGS halo guard."""
    h, w = mask.shape
    pad = np.pad(mask, 2, mode="constant", constant_values=False)
    out = np.zeros_like(mask, dtype=bool)
    for dy in range(5):
        for dx in range(5):
            out |= pad[dy:dy + h, dx:dx + w]
    return out


def _prepare_session_precomp(entry: Dict[str, Any]) -> Dict[str, Any]:
    """Precompute 320x180 gray, Sobel edge, PGS mask, and flat CAN arrays once per session."""
    if entry.get("precomp") is not None:
        return entry["precomp"]

    frames_t = np.asarray(entry["frames_t_ms"], dtype=np.float64)
    n_fr = len(frames_t)
    w_s, h_s = 320, 180
    gray = np.empty((n_fr, h_s, w_s), dtype=np.float32)
    edge = np.empty((n_fr, h_s, w_s), dtype=np.float32)
    valid = np.empty((n_fr, h_s, w_s), dtype=bool)

    for idx in range(n_fr):
        if entry["kind"] == "mp4":
            im = Image.open(io.BytesIO(entry["jpegs"][idx])).convert("RGB")
        else:
            im = Image.open(entry["frame_paths"][idx]).convert("RGB")
        if im.size != (w_s, h_s):
            im = im.resize((w_s, h_s), Image.BILINEAR)
        arr = np.asarray(im, dtype=np.float32) / 255.0
        mx = np.max(arr, axis=2)
        mn = np.min(arr, axis=2)
        sat = (mx - mn) / (mx + 1e-5)
        pgs = (sat > 0.14) & (mx > 0.28)
        valid[idx] = ~_dilate_mask_2px(pgs)

        g = 0.299 * arr[:, :, 0] + 0.587 * arr[:, :, 1] + 0.114 * arr[:, :, 2]
        gray[idx] = g
        gx = np.zeros_like(g)
        gy = np.zeros_like(g)
        gx[:, 1:-1] = 0.5 * (g[:, 2:] - g[:, :-2])
        gy[1:-1, :] = 0.5 * (g[2:, :] - g[:-2, :])
        edge[idx] = np.hypot(gx, gy)

    whl_t, whl_rl, whl_rr, whl_g = [], [], [], []
    sas_t, sas_v = [], []
    last_gear = 7
    for r in entry["records"]:
        kind = r[1]
        if kind == 2:
            last_gear = int(r[2])
        elif kind == 1:
            sas_t.append(float(r[0]))
            sas_v.append(float(r[2]))
        elif kind == 0:
            whl_t.append(float(r[0]))
            whl_rl.append(float(r[4]))
            whl_rr.append(float(r[5]))
            whl_g.append(last_gear)

    precomp = {
        "frames_t": frames_t,
        "gray": gray,
        "edge": edge,
        "valid": valid,
        "whl_t": np.asarray(whl_t, dtype=np.float64),
        "whl_rl": np.asarray(whl_rl, dtype=np.float64),
        "whl_rr": np.asarray(whl_rr, dtype=np.float64),
        "whl_g": np.asarray(whl_g, dtype=np.int32),
        "sas_t": np.asarray(sas_t, dtype=np.float64),
        "sas_v": np.asarray(sas_v, dtype=np.float64),
        "valid_u_min": float(entry.get("valid_u_min", 24)),
        "valid_u_max": float(entry.get("valid_u_max", 1255)),
    }
    entry["precomp"] = precomp
    return precomp


def _integrate_odom_core_py(
    pre: Dict[str, Any],
    p: Dict[str, float],
    steer_ratio: float,
    latency_ms: float,
    sas_offset_deg: float,
    abs_tail_cut: bool = False,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, int]:
    """Shared Python Ackermann odometry integrator with optional ABS 1/t tail cut."""
    wt = pre["whl_t"]
    wrl = pre["whl_rl"]
    wrr = pre["whl_rr"]
    wg = pre["whl_g"]
    st = pre["sas_t"]
    sv = pre["sas_v"]
    n_w = len(wt)
    if n_w == 0:
        n_f = len(pre["frames_t"])
        z = np.zeros(n_f, dtype=np.float64)
        zi = np.zeros(n_f, dtype=np.int32)
        return z, z, z, z, zi, zi, z, z, 0

    xs = np.zeros(n_w, dtype=np.float64)
    ys = np.zeros(n_w, dtype=np.float64)
    psis = np.zeros(n_w, dtype=np.float64)
    cums = np.zeros(n_w, dtype=np.float64)
    revs = np.zeros(n_w, dtype=np.int32)
    spds = 0.5 * (wrl + wrr)

    if len(st) > 0:
        s_idx = np.clip(np.searchsorted(st, wt, side="right") - 1, 0, len(st) - 1)
        sas_arr = sv[s_idx]
    else:
        sas_arr = np.zeros(n_w, dtype=np.float64)

    w_diff = max(0.0, min(2.0, float(p.get("wheel_diff_weight_pct", 45.0)) / 100.0))
    sr = max(9.0, float(steer_ratio))
    wb = float(p.get("wheelbase_m", 2.7))
    re_eff = float(p.get("effective_rear_track_m", 1.515))

    sign = 1 if int(wg[0]) == 5 else -1
    x = 0.0
    y = 0.0
    psi = 0.0
    cum_d = 0.0
    rev_cnt = 0
    in_tail = False
    tail_cuts = 0
    for i in range(n_w):
        vk = float(spds[i])
        g = int(wg[i])
        des = 1 if g == 5 else (-1 if g == 7 else 0)
        if des != 0 and des != sign:
            lo = max(0, i - 4)
            hi = min(n_w, i + 5)
            min_v = float(np.min(spds[lo:hi]))
            if min_v < 0.35 or vk < 0.25:
                sign = des
                rev_cnt += 1
                in_tail = False
        if abs_tail_cut and i > 0:
            dt_tail = max(0.0, min(0.5, (wt[i] - wt[i - 1]) * 0.001))
            if vk > float(spds[i - 1]) + 0.05:
                in_tail = False
            elif dt_tail > 0.01 and vk < 0.75:
                v0_mps = float(spds[i - 1]) / 3.6
                v1_mps = vk / 3.6
                if v1_mps > 0.01 and v0_mps > v1_mps:
                    dinv = (1.0 / v1_mps) - (1.0 / v0_mps)
                    if dinv > 1e-4 and (dt_tail / dinv) < 0.085:
                        in_tail = True
            if in_tail and vk >= 0.20:
                tail_cuts += 1

        v_eff = 0.0 if (vk < 0.20 or (abs_tail_cut and in_tail)) else vk
        v_mps = v_eff / 3.6
        if i > 0:
            dt = max(0.0, min(0.5, (wt[i] - wt[i - 1]) * 0.001))
            ds = sign * v_mps * dt
            delta = math.radians((float(sas_arr[i]) - sas_offset_deg) / sr)
            omega_sas = (sign * v_mps / wb) * math.tan(delta)
            omega_whl = sign * ((float(wrr[i]) - float(wrl[i])) / 3.6) / re_eff
            omega = omega_sas
            if w_diff > 0.0 and v_eff >= 1.2 and abs(omega_sas) >= 0.04:
                if (omega_whl * omega_sas > 0.0
                        and abs(omega_whl) >= 0.65 * abs(omega_sas)
                        and abs(omega_whl) <= 1.45 * abs(omega_sas)):
                    spd_ramp = min(1.0, (v_eff - 1.2) / 1.3)
                    w_w = w_diff * spd_ramp
                    omega = (1.0 - w_w) * omega_sas + w_w * omega_whl
            d_psi = omega * dt
            psi_mid = psi + 0.5 * d_psi
            x += ds * math.cos(psi_mid)
            y += ds * math.sin(psi_mid)
            psi += d_psi
            cum_d += abs(ds)
        xs[i] = x
        ys[i] = y
        psis[i] = psi
        cums[i] = cum_d
        revs[i] = rev_cnt

    qt = pre["frames_t"] - float(latency_ms)
    wi = np.clip(np.searchsorted(wt, qt, side="right") - 1, 0, n_w - 1)
    wj = np.minimum(n_w - 1, wi + 1)
    denom = wt[wj] - wt[wi]
    a = np.where(denom > 0.0, np.clip((qt - wt[wi]) / np.where(denom > 0.0, denom, 1.0), 0.0, 1.0), 0.0)
    px = xs[wi] + a * (xs[wj] - xs[wi])
    py = ys[wi] + a * (ys[wj] - ys[wi])
    ppsi = psis[wi] + a * (psis[wj] - psis[wi])
    pcum = cums[wi] + a * (cums[wj] - cums[wi])
    peff_spd = np.where((abs_tail_cut & (spds < 0.20)), 0.0, spds)
    return px, py, ppsi, pcum, revs[wi], wg[wi], peff_spd[wi], sas_arr[wi], tail_cuts


def _integrate_odom_py(
    pre: Dict[str, Any],
    p: Dict[str, float],
    steer_ratio: float,
    latency_ms: float,
    sas_offset_deg: float,
    abs_tail_cut: bool = False,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Python 1:1 mirror of integrateSessionOdometry() returning (px, py, ppsi, prev_cnt, pspd)."""
    px, py, ppsi, _, revs, _, spds, _, _ = _integrate_odom_core_py(
        pre, p, steer_ratio, latency_ms, sas_offset_deg, abs_tail_cut=abs_tail_cut
    )
    return px, py, ppsi, revs, spds


def _integrate_odom_v2_py(
    pre: Dict[str, Any],
    p: Dict[str, float],
    steer_ratio: float,
    latency_ms: float,
    sas_offset_deg: float,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, int]:
    """V2 odometry with ABS 60-tooth 1/t timeout tail rejection and full frame arrays."""
    return _integrate_odom_core_py(
        pre, p, steer_ratio, latency_ms, sas_offset_deg, abs_tail_cut=True
    )


def _pick_even_subset(items: List[Tuple[int, int]], k: int) -> List[Tuple[int, int]]:
    if len(items) <= k:
        return items
    idx = np.linspace(0, len(items) - 1, k, dtype=int)
    return [items[int(i)] for i in idx]


def _bilinear_sample(arr2d: np.ndarray, ux: np.ndarray, vy: np.ndarray) -> np.ndarray:
    """Fast vectorized bilinear sampling on (180, 320) array."""
    x0 = np.floor(ux).astype(np.int32)
    y0 = np.floor(vy).astype(np.int32)
    wx = ux - x0
    wy = vy - y0
    x1 = np.minimum(319, x0 + 1)
    y1 = np.minimum(179, y0 + 1)
    x0c = np.clip(x0, 0, 319)
    y0c = np.clip(y0, 0, 179)
    v00 = arr2d[y0c, x0c]
    v10 = arr2d[y0c, x1]
    v01 = arr2d[y1, x0c]
    v11 = arr2d[y1, x1]
    return (1.0 - wy) * ((1.0 - wx) * v00 + wx * v10) + wy * ((1.0 - wx) * v01 + wx * v11)


def auto_calibrate_session(session_id: str, cur_params: Dict[str, Any]) -> Dict[str, Any]:
    """One-click joint optics + CAN odometry multi-frame optimization over a loaded session."""
    t0 = time.perf_counter()
    with CACHE_LOCK:
        entry = ACTIVE_SESSION_CACHE.get(session_id)
    if not entry:
        raise ValueError("로드된 세션을 찾을 수 없습니다. 세션을 다시 불러와주세요.")

    pre = _prepare_session_precomp(entry)
    n_fr = len(pre["frames_t"])
    if n_fr < 6:
        raise ValueError("자동 보정을 위한 세션 프레임이 부족합니다 (최소 6프레임 필요).")

    p = dict(cur_params)
    pid = str(p.get("profile_id", "de22ev"))
    prof = PROFILES.get(pid, PROFILES["de22ev"])

    pitch_trim = float(p.get("pitch_trim", 0.0))
    yaw_trim = float(p.get("yaw_trim", 0.0))
    sr_init = float(p.get("default_steer_ratio", prof["default_steer_ratio"]))
    lat_init = float(p.get("camera_latency_ms", 60.0))
    sas_init = float(p.get("sas_offset_deg", 0.0))

    # Mine balanced overlapping pairs using initial odometry
    px0, py0, psi0, rev0, spd0 = _integrate_odom_py(pre, p, sr_init, lat_init, sas_init)
    rd_cands: List[Tuple[int, int]] = []
    turn_cands: List[Tuple[int, int]] = []
    str_cands: List[Tuple[int, int]] = []
    any_cands: List[Tuple[int, int]] = []

    for i in range(0, n_fr - 2, 2):
        for j in range(i + 2, min(n_fr, i + 70), 2):
            dist = math.hypot(float(px0[j] - px0[i]), float(py0[j] - py0[i]))
            dpsi_deg = abs(math.degrees(float(psi0[j] - psi0[i])))
            if dpsi_deg > 180.0:
                dpsi_deg = abs(360.0 - dpsi_deg)
            if 0.15 <= dist <= 1.60 and dpsi_deg <= 38.0:
                any_cands.append((i, j))
            if not (0.25 <= dist <= 1.25 and dpsi_deg <= 32.0):
                continue
            if int(rev0[i]) != int(rev0[j]):
                rd_cands.append((i, j))
            elif float(spd0[i]) >= 0.30 and float(spd0[j]) >= 0.30:
                if dpsi_deg >= 6.0:
                    turn_cands.append((i, j))
                else:
                    str_cands.append((i, j))

    rd_sel = _pick_even_subset(rd_cands, 6)
    turn_sel = _pick_even_subset(turn_cands, 4)
    str_sel = _pick_even_subset(str_cands, 4)
    pairs = rd_sel + turn_sel + str_sel
    if len(pairs) < 6:
        used = set(pairs)
        extras = [c for c in any_cands if c not in used]
        pairs = pairs + _pick_even_subset(extras, 12 - len(pairs))
    if len(pairs) < 2:
        raise ValueError("자동 보정에 필요한 이동 구간을 찾지 못했습니다 (차량이 0.25m 이상 이동한 세션 필요).")

    # Vehicle near-ground sampling grid (42 x 68 = 2,856 points)
    d_grid = np.linspace(0.25, 1.85, 42, dtype=np.float64)
    y_grid = np.linspace(-1.40, 1.40, 68, dtype=np.float64)
    dg, yg = np.meshgrid(d_grid, y_grid, indexing="ij")
    d_beh_i = dg.ravel()
    y_veh_i = yg.ravel()

    u_min_px = pre["valid_u_min"]
    u_max_px = pre["valid_u_max"]
    min_v_px = float(p.get("min_v_px", prof["min_v_px"]))
    bumper_edge = float(p.get("bumper_v_edge", prof["bumper_v_edge"]))
    bumper_arch = float(p.get("bumper_v_arch", prof["bumper_v_arch"]))
    scale_x = 320.0 / 1280.0
    scale_y = 180.0 / 720.0

    # Profile effective defaults for bounds & gentle physical priors
    prof_pitch_eff = float(prof["pitch_deg"]) + float(prof.get("default_pitch_trim", 0.0))
    prof_yaw_eff = float(prof["yaw_deg"]) + float(prof.get("default_yaw_trim", 0.0))
    prof_roll = float(prof["roll_deg"])
    prof_cz = float(prof["cam_z"])
    prof_cx = float(prof["cam_x"])
    prof_k1 = float(prof["k1"])
    prof_sr = float(prof["default_steer_ratio"])

    bounds = [
        (max(5.0, prof_pitch_eff - 12.0), min(65.0, prof_pitch_eff + 12.0)),
        (prof_yaw_eff - 8.0, prof_yaw_eff + 8.0),
        (-6.0, 6.0),
        (max(0.40, prof_cz - 0.22), min(1.60, prof_cz + 0.22)),
        (max(-1.60, prof_cx - 0.25), min(-0.35, prof_cx + 0.25)),
        (-0.15, 0.20),
        (10.5, 16.5),
        (-250.0, 450.0),
        (-3.5, 3.5),
        (0.82, 1.18),
    ]
    lo_b = np.array([b[0] for b in bounds], dtype=np.float64)
    hi_b = np.array([b[1] for b in bounds], dtype=np.float64)

    x0 = np.clip(np.array([
        float(p.get("pitch_deg", prof["pitch_deg"])) + pitch_trim,
        float(p.get("yaw_deg", prof["yaw_deg"])) + yaw_trim,
        float(p.get("roll_deg", prof_roll)),
        float(p.get("cam_z", prof_cz)),
        float(p.get("cam_x", prof_cx)),
        float(p.get("k1", prof_k1)),
        sr_init,
        lat_init,
        sas_init,
        1.0,
    ], dtype=np.float64), lo_b, hi_b)

    x_prof = np.clip(np.array([
        prof_pitch_eff, prof_yaw_eff, prof_roll, prof_cz, prof_cx,
        prof_k1, prof_sr, 60.0, 0.0, 1.0,
    ], dtype=np.float64), lo_b, hi_b)

    # Prior weights scaled gently relative to truncated L1+Sobel (~0.07..0.15)
    prior_center = x_prof
    prior_scale = np.array([8.0, 4.0, 2.5, 0.12, 0.14, 0.05, 1.5, 180.0, 2.0, 0.12], dtype=np.float64)
    prior_weight = np.array([0.0020, 0.0015, 0.0025, 0.0018, 0.0015, 0.0020, 0.0012, 0.0005, 0.0012, 0.0020], dtype=np.float64)

    gray_arr = pre["gray"]
    edge_arr = pre["edge"]
    val_arr = pre["valid"]
    base_optics = {
        "fx": float(p.get("fx", prof["fx"])),
        "fy": float(p.get("fy", prof["fy"])),
        "k2": float(p.get("k2", prof["k2"])),
        "cx": float(p.get("cx", prof["cx"])),
        "cy": float(p.get("cy", prof["cy"])),
    }

    nfev_box = [0]

    def eval_data_loss(vec: np.ndarray) -> float:
        nfev_box[0] += 1
        pitch_e, yaw_e, roll_e, cz_e, cx_e, k1_e, sr_e, lat_e, sas_e, f_scale = [float(v) for v in vec]
        opt_p = dict(base_optics)
        opt_p["fx"] = base_optics["fx"] * f_scale
        opt_p["fy"] = base_optics["fy"] * f_scale
        opt_p["pitch_deg"] = pitch_e
        opt_p["yaw_deg"] = yaw_e
        opt_p["roll_deg"] = roll_e
        opt_p["cam_z"] = cz_e
        opt_p["k1"] = k1_e

        # Project frame-i ground grid once per evaluation
        ui, vi, val_i = project_ground_to_image_pts(d_beh_i, y_veh_i, opt_p)
        sxi = (ui - 640.0) / 640.0
        bump_i = bumper_edge + bumper_arch * (1.0 - sxi * sxi) - 4.0
        ok_i_base = val_i & (ui >= u_min_px) & (ui <= u_max_px) & (vi >= min_v_px) & (vi < bump_i)
        if np.count_nonzero(ok_i_base) < 100:
            return 0.40

        uxi_all = ui * scale_x
        vyi_all = vi * scale_y
        ix_i_all = np.clip(np.rint(uxi_all).astype(np.int32), 0, 319)
        iy_i_all = np.clip(np.rint(vyi_all).astype(np.int32), 0, 179)

        px, py, ppsi, _, _ = _integrate_odom_py(pre, p, sr_e, lat_e, sas_e)
        xv_i = cx_e - d_beh_i
        yv_i = y_veh_i

        pair_losses = []
        for idx_i, idx_j in pairs:
            ci = math.cos(float(ppsi[idx_i]))
            si = math.sin(float(ppsi[idx_i]))
            cj = math.cos(float(ppsi[idx_j]))
            sj = math.sin(float(ppsi[idx_j]))
            wx = float(px[idx_i]) + ci * xv_i - si * yv_i
            wy = float(py[idx_i]) + si * xv_i + ci * yv_i
            dxw = wx - float(px[idx_j])
            dyw = wy - float(py[idx_j])
            xv_j = cj * dxw + sj * dyw
            yv_j = -sj * dxw + cj * dyw
            d_beh_j = cx_e - xv_j

            # Restrict to points within valid rear view distance for j
            near_j = (d_beh_j >= 0.16) & (d_beh_j <= 2.40) & (np.abs(yv_j) <= 2.10) & ok_i_base
            if np.count_nonzero(near_j) < 80:
                pair_losses.append(0.35)
                continue

            uj, vj, val_j = project_ground_to_image_pts(d_beh_j[near_j], yv_j[near_j], opt_p)
            sxj = (uj - 640.0) / 640.0
            bump_j = bumper_edge + bumper_arch * (1.0 - sxj * sxj) - 4.0
            ok_j = val_j & (uj >= u_min_px) & (uj <= u_max_px) & (vj >= min_v_px) & (vj < bump_j)
            if np.count_nonzero(ok_j) < 80:
                pair_losses.append(0.35)
                continue

            uxj = uj[ok_j] * scale_x
            vyj = vj[ok_j] * scale_y
            ix_j = np.clip(np.rint(uxj).astype(np.int32), 0, 319)
            iy_j = np.clip(np.rint(vyj).astype(np.int32), 0, 179)

            uxi = uxi_all[near_j][ok_j]
            vyi = vyi_all[near_j][ok_j]
            ix_i = ix_i_all[near_j][ok_j]
            iy_i = iy_i_all[near_j][ok_j]

            pgs_ok = val_arr[idx_i, iy_i, ix_i] & val_arr[idx_j, iy_j, ix_j]
            if np.count_nonzero(pgs_ok) < 80:
                pair_losses.append(0.35)
                continue

            uxi_f = uxi[pgs_ok]
            vyi_f = vyi[pgs_ok]
            uxj_f = uxj[pgs_ok]
            vyj_f = vyj[pgs_ok]

            gi = _bilinear_sample(gray_arr[idx_i], uxi_f, vyi_f)
            gj = _bilinear_sample(gray_arr[idx_j], uxj_f, vyj_f)
            gi0 = gi - float(np.mean(gi))
            gj0 = gj - float(np.mean(gj))
            photo = float(np.mean(np.minimum(np.abs(gi0 - gj0), 0.22)))

            ei = _bilinear_sample(edge_arr[idx_i], uxi_f, vyi_f)
            ej = _bilinear_sample(edge_arr[idx_j], uxj_f, vyj_f)
            edge_l = float(np.mean(np.minimum(np.abs(ei - ej), 0.18)))
            pair_losses.append(photo + 1.4 * edge_l)

        return float(np.mean(pair_losses))

    def eval_total_loss(vec: np.ndarray) -> float:
        data_l = eval_data_loss(vec)
        diff = (vec - prior_center) / prior_scale
        reg = float(np.sum(prior_weight * diff * diff))
        return data_l + reg

    before_loss = eval_data_loss(x0)

    # Stage 1: coarse 1D sweep on latency & pitch + profile seed check
    x_seed = x0.copy()
    best_s1 = eval_total_loss(x_seed)
    best_lat = x_seed[7]
    for lat_try in (-120.0, 0.0, 60.0, 120.0, 220.0):
        cand = x_seed.copy()
        cand[7] = float(np.clip(lat_try, lo_b[7], hi_b[7]))
        val = eval_total_loss(cand)
        if val < best_s1:
            best_s1 = val
            best_lat = cand[7]
    x_seed[7] = best_lat

    best_pitch = x_seed[0]
    for dp in (-4.0, -2.0, 0.0, 2.0, 4.0):
        cand = x_seed.copy()
        cand[0] = float(np.clip(x_seed[0] + dp, lo_b[0], hi_b[0]))
        val = eval_total_loss(cand)
        if val < best_s1:
            best_s1 = val
            best_pitch = cand[0]
    x_seed[0] = best_pitch

    best_fs = x_seed[9]
    for fs_try in (0.90, 1.00, 1.10):
        cand = x_seed.copy()
        cand[9] = float(np.clip(fs_try, lo_b[9], hi_b[9]))
        val = eval_total_loss(cand)
        if val < best_s1:
            best_s1 = val
            best_fs = cand[9]
    x_seed[9] = best_fs

    if eval_total_loss(x_prof) < best_s1:
        x_seed = x_prof.copy()

    # Stage 2: bounded Powell refinement
    res = minimize(
        eval_total_loss,
        x_seed,
        method="Powell",
        bounds=bounds,
        options={"maxfev": 280, "xtol": 1e-3, "ftol": 1e-4},
    )
    x_opt = np.clip(res.x, lo_b, hi_b)
    after_opt_data = eval_data_loss(x_opt)

    if after_opt_data < before_loss:
        x_final = x_opt
        after_loss = after_opt_data
        imp_pct = round(100.0 * (before_loss - after_loss) / max(before_loss, 1e-9), 1)
    else:
        x_final = x0
        after_loss = before_loss
        imp_pct = 0.0

    out = dict(p)
    f_scale_final = float(x_final[9])
    out["fx"] = round(base_optics["fx"] * f_scale_final, 4)
    out["fy"] = round(base_optics["fy"] * f_scale_final, 4)
    out["pitch_deg"] = round(float(x_final[0]) - pitch_trim, 4)
    out["yaw_deg"] = round(float(x_final[1]) - yaw_trim, 4)
    out["pitch_trim"] = pitch_trim
    out["yaw_trim"] = yaw_trim
    out["roll_deg"] = round(float(x_final[2]), 4)
    out["cam_z"] = round(float(x_final[3]), 4)
    out["cam_x"] = round(float(x_final[4]), 4)
    out["k1"] = round(float(x_final[5]), 4)
    out["default_steer_ratio"] = round(float(x_final[6]), 3)
    out["camera_latency_ms"] = round(float(x_final[7]), 0)
    out["sas_offset_deg"] = round(float(x_final[8]), 2)

    elapsed = round(time.perf_counter() - t0, 2)
    return {
        "params": out,
        "before_loss": round(before_loss, 5),
        "after_loss": round(after_loss, 5),
        "improvement_pct": imp_pct,
        "elapsed_sec": elapsed,
        "nfev": int(nfev_box[0]),
        "pairs": {
            "total": len(pairs),
            "rd": len(rd_sel),
            "turn": len(turn_sel),
            "straight": len(str_sel),
        },
    }


def solve_frame_offset(
    session_id: str,
    cur_params: Dict[str, Any],
    frame_idx: int,
    freeze_mode: str,
    dx_m: float,
    dy_m: float,
    dtheta_deg: float,
    include_latency: bool = False,
) -> Dict[str, Any]:
    """Invert a user's visual live-wedge shift (dx, dy, dtheta) at frozen frame k into standard parameters."""
    t0 = time.perf_counter()
    if abs(dx_m) + abs(dy_m) + abs(dtheta_deg) < 1e-4:
        raise ValueError("먼저 좌우/앞뒤/회전 오프셋을 이동시킨 뒤 반영을 눌러주세요.")

    with CACHE_LOCK:
        entry = ACTIVE_SESSION_CACHE.get(session_id)
    if not entry:
        raise ValueError("로드된 세션을 찾을 수 없습니다. 세션을 다시 불러와주세요.")

    pre = _prepare_session_precomp(entry)
    n_fr = len(pre["frames_t"])
    k = int(frame_idx)
    if k <= 0 or k >= n_fr:
        raise ValueError("비교할 이전 바닥이 있는 주행 중간 프레임(2번 이후)을 선택해주세요.")

    p = dict(cur_params)
    pid = str(p.get("profile_id", "de22ev"))
    prof = PROFILES.get(pid, PROFILES["de22ev"])

    pitch_trim = float(p.get("pitch_trim", 0.0))
    yaw_trim = float(p.get("yaw_trim", 0.0))
    sr0 = float(p.get("default_steer_ratio", prof["default_steer_ratio"]))
    lat0 = float(p.get("camera_latency_ms", 60.0))
    sas0 = float(p.get("sas_offset_deg", 0.0))

    opt0 = {
        "fx": float(p.get("fx", prof["fx"])),
        "fy": float(p.get("fy", prof["fy"])),
        "k1": float(p.get("k1", prof["k1"])),
        "k2": float(p.get("k2", prof["k2"])),
        "cx": float(p.get("cx", prof["cx"])),
        "cy": float(p.get("cy", prof["cy"])),
        "pitch_deg": float(p.get("pitch_deg", prof["pitch_deg"])) + pitch_trim,
        "yaw_deg": float(p.get("yaw_deg", prof["yaw_deg"])) + yaw_trim,
        "roll_deg": float(p.get("roll_deg", prof["roll_deg"])),
        "cam_z": float(p.get("cam_z", prof["cam_z"])),
        "cam_x": float(p.get("cam_x", prof["cam_x"])),
    }

    px0, py0, ppsi0, rev0, _ = _integrate_odom_py(pre, p, sr0, lat0, sas0)

    # 5x5 rear ground wedge grid in frame k
    ds, ys = np.meshgrid(
        np.linspace(0.40, 1.70, 5, dtype=np.float64),
        np.linspace(-1.05, 1.05, 5, dtype=np.float64),
        indexing="ij",
    )
    pts_d = ds.ravel()
    pts_y = ys.ravel()
    uk_all, vk_all, val_k = project_ground_to_image_pts(pts_d, pts_y, opt0)

    u_min_px = pre["valid_u_min"]
    u_max_px = pre["valid_u_max"]
    min_v_px = float(p.get("min_v_px", prof["min_v_px"]))
    bumper_edge = float(p.get("bumper_v_edge", prof["bumper_v_edge"]))
    bumper_arch = float(p.get("bumper_v_arch", prof["bumper_v_arch"]))
    sx_k = (uk_all - 640.0) / 640.0
    bump_k = bumper_edge + bumper_arch * (1.0 - sx_k * sx_k) - 4.0
    ok_k = val_k & (uk_all >= u_min_px) & (uk_all <= u_max_px) & (vk_all >= min_v_px) & (vk_all < bump_k)
    if np.count_nonzero(ok_k) < 4:
        raise ValueError("현재 카메라 파라미터에서 유효한 후방 바닥 영역이 부족합니다.")

    pts_d = pts_d[ok_k]
    pts_y = pts_y[ok_k]
    uk_all = uk_all[ok_k]
    vk_all = vk_all[ok_k]

    # Exact user-shifted wedge world target (mirrors VS_REPLAY_WEDGE uNudgeXY / uNudgeRotCS)
    rad = math.radians(float(dtheta_deg))
    c_n, s_n = math.cos(rad), math.sin(rad)
    rx = -pts_d
    ry = pts_y
    cx0 = opt0["cam_x"]
    xv_tgt = cx0 + c_n * rx - s_n * ry + float(dx_m)
    yv_tgt = s_n * rx + c_n * ry + float(dy_m)

    ck0, sk0 = math.cos(float(ppsi0[k])), math.sin(float(ppsi0[k]))
    wx_tgt = float(px0[k]) + ck0 * xv_tgt - sk0 * yv_tgt
    wy_tgt = float(py0[k]) + sk0 * xv_tgt + ck0 * yv_tgt

    # Candidate reference frames drawn in frozen background mosaic
    if freeze_mode == "prev_gear" and int(rev0[k]) >= 1:
        cands = [i for i in range(k) if int(rev0[i]) == int(rev0[k]) - 1]
    else:
        cands = list(range(max(0, k - 45), max(1, k - 2)))
    if not cands:
        cands = list(range(k))

    def find_best_ref(cand_list: List[int]) -> Tuple[int, np.ndarray, np.ndarray, np.ndarray]:
        best_score = (-1, -1e9)
        best_tup: Optional[Tuple[int, np.ndarray, np.ndarray, np.ndarray]] = None
        for idx_r in cand_list:
            cr, sr_r = math.cos(float(ppsi0[idx_r])), math.sin(float(ppsi0[idx_r]))
            dxw = wx_tgt - float(px0[idx_r])
            dyw = wy_tgt - float(py0[idx_r])
            xv_r = cr * dxw + sr_r * dyw
            yv_r = -sr_r * dxw + cr * dyw
            d_r = cx0 - xv_r
            in_wedge = (d_r >= 0.22) & (d_r <= 2.30) & (np.abs(yv_r) <= 1.95)
            if np.count_nonzero(in_wedge) < 3:
                continue
            ur, vr, valr = project_ground_to_image_pts(d_r, yv_r, opt0)
            sxr = (ur - 640.0) / 640.0
            bumpr = bumper_edge + bumper_arch * (1.0 - sxr * sxr) - 4.0
            okr = in_wedge & valr & (ur >= u_min_px) & (ur <= u_max_px) & (vr >= min_v_px) & (vr < bumpr)
            cnt = int(np.count_nonzero(okr))
            if cnt < 3:
                continue
            cam_dist = math.hypot(float(px0[idx_r] - px0[k]), float(py0[idx_r] - py0[k]))
            score = (cnt, -cam_dist)
            if score > best_score:
                best_score = score
                best_tup = (idx_r, okr, ur, vr)
        if best_tup is None:
            return -1, np.zeros(0, dtype=bool), np.zeros(0), np.zeros(0)
        return best_tup

    ref_idx, okr, ur_all, vr_all = find_best_ref(cands)
    if ref_idx < 0:
        ref_idx, okr, ur_all, vr_all = find_best_ref(list(range(k)))
    if ref_idx < 0:
        raise ValueError("선택한 시점과 겹치는 이전 바닥 구간이 부족합니다. 조금 앞/뒤 프레임에서 시도하세요.")

    uk = uk_all[okr]
    vk = vk_all[okr]
    ur = ur_all[okr]
    vr = vr_all[okr]

    base_pitch = opt0["pitch_deg"]
    base_yaw = opt0["yaw_deg"]
    base_roll = opt0["roll_deg"]
    base_cz = opt0["cam_z"]
    base_cx = opt0["cam_x"]

    vec0_list = [sr0, base_yaw, base_cx, base_roll, base_pitch, base_cz]
    lo_list = [9.8, base_yaw - 4.0, max(-1.60, base_cx - 0.20), max(-6.0, base_roll - 1.5), max(5.0, base_pitch - 1.8), max(0.40, base_cz - 0.06)]
    hi_list = [18.0, base_yaw + 4.0, min(-0.35, base_cx + 0.20), min(6.0, base_roll + 1.5), min(65.0, base_pitch + 1.8), min(1.60, base_cz + 0.06)]
    if include_latency:
        vec0_list.append(lat0)
        lo_list.append(-300.0)
        hi_list.append(600.0)

    x_init = np.clip(np.array(vec0_list, dtype=np.float64), np.array(lo_list), np.array(hi_list))
    lo_b = np.array(lo_list, dtype=np.float64)
    hi_b = np.array(hi_list, dtype=np.float64)
    w_lon = 12.0 if abs(dx_m) >= 0.015 else 6.0

    def eval_residuals(vec: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        sr_v = float(vec[0])
        yaw_v = float(vec[1])
        cx_v = float(vec[2])
        roll_v = float(vec[3])
        pitch_v = float(vec[4])
        cz_v = float(vec[5])
        lat_v = float(vec[6]) if include_latency else lat0

        opt = dict(opt0)
        opt["yaw_deg"] = yaw_v
        opt["cam_x"] = cx_v
        opt["roll_deg"] = roll_v
        opt["pitch_deg"] = pitch_v
        opt["cam_z"] = cz_v

        px, py, ppsi, _, _ = _integrate_odom_py(pre, p, sr_v, lat_v, sas0)
        dk, yk = unproject_image_to_ground_pts(uk, vk, opt)
        xvk = cx_v - dk
        ck, sk = math.cos(float(ppsi[k])), math.sin(float(ppsi[k]))
        wxk = float(px[k]) + ck * xvk - sk * yk
        wyk = float(py[k]) + sk * xvk + ck * yk

        dr, yr = unproject_image_to_ground_pts(ur, vr, opt)
        xvr = cx_v - dr
        cr, sr_r = math.cos(float(ppsi[ref_idx])), math.sin(float(ppsi[ref_idx]))
        wxr = float(px[ref_idx]) + cr * xvr - sr_r * yr
        wyr = float(py[ref_idx]) + sr_r * xvr + cr * yr

        # Express misalignment in frame k vehicle axes (ex = fore/aft, ey = left/right)
        ex_v = ck * (wxk - wxr) + sk * (wyk - wyr)
        ey_v = -sk * (wxk - wxr) + ck * (wyk - wyr)

        reg = [
            (sr_v - float(x_init[0])) * 0.08,
            (yaw_v - float(x_init[1])) * 0.25,
            (cx_v - float(x_init[2])) * 1.0,
            (roll_v - float(x_init[3])) * 0.8,
            (pitch_v - float(x_init[4])) * 0.7,
            (cz_v - float(x_init[5])) * 4.5,
        ]
        if include_latency:
            reg.append((lat_v - lat0) * 0.002)
        total_vec = np.concatenate([ey_v * 14.0, ex_v * w_lon, np.array(reg, dtype=np.float64)])
        return total_vec, ex_v, ey_v

    sol = least_squares(lambda v: eval_residuals(v)[0], x_init, bounds=(lo_b, hi_b), method="trf", max_nfev=120)
    _, ex_sol, ey_sol = eval_residuals(sol.x)
    lat_err_cm = float(np.sqrt(np.mean(ey_sol * ey_sol)) * 100.0)
    lon_err_cm = float(np.sqrt(np.mean(ex_sol * ex_sol)) * 100.0)

    out = dict(p)
    out["default_steer_ratio"] = round(float(sol.x[0]), 3)
    out["yaw_deg"] = round(float(sol.x[1]) - yaw_trim, 4)
    out["cam_x"] = round(float(sol.x[2]), 4)
    out["roll_deg"] = round(float(sol.x[3]), 4)
    out["pitch_deg"] = round(float(sol.x[4]) - pitch_trim, 4)
    out["cam_z"] = round(float(sol.x[5]), 4)
    out["pitch_trim"] = pitch_trim
    out["yaw_trim"] = yaw_trim
    if include_latency:
        out["camera_latency_ms"] = round(float(sol.x[6]), 0)

    return {
        "params": out,
        "ref_idx": int(ref_idx),
        "overlap_pts": int(len(uk)),
        "lat_err_cm": round(lat_err_cm, 2),
        "lon_err_cm": round(lon_err_cm, 2),
        "elapsed_ms": round((time.perf_counter() - t0) * 1000.0, 1),
    }


def _box_blur_2d(arr: np.ndarray, r: int = 4) -> np.ndarray:
    """Separable edge-padded 2D box blur in pure NumPy."""
    k = 2 * r + 1
    inv_k = 1.0 / float(k)
    p = np.pad(arr.astype(np.float64), ((r, r), (0, 0)), mode="edge")
    cs = np.empty((p.shape[0] + 1, p.shape[1]), dtype=np.float64)
    cs[0, :] = 0.0
    np.cumsum(p, axis=0, out=cs[1:, :])
    v = (cs[k:, :] - cs[:-k, :]) * inv_k
    p2 = np.pad(v, ((0, 0), (r, r)), mode="edge")
    cs2 = np.empty((p2.shape[0], p2.shape[1] + 1), dtype=np.float64)
    cs2[:, 0] = 0.0
    np.cumsum(p2, axis=1, out=cs2[:, 1:])
    return ((cs2[:, k:] - cs2[:, :-k]) * inv_k).astype(np.float32)


def _erode_mask_2px(wmap: np.ndarray, thresh: float = 0.30) -> np.ndarray:
    """5x5 boolean erosion so finite-difference map gradients never sample border cliffs."""
    b = wmap > thresh
    out = b.copy()
    for dy in (-2, -1, 0, 1, 2):
        for dx in (-2, -1, 0, 1, 2):
            out &= np.roll(np.roll(b, dy, axis=0), dx, axis=1)
    return out


def compute_v2_closed_loop_poses(session_id: str, cur_params: Dict[str, Any]) -> Dict[str, Any]:
    """V2 closed-loop visual-CAN pose estimation (ABS 1/t tail cut + edge-weighted Gauss-Newton)."""
    t0 = time.perf_counter()
    with CACHE_LOCK:
        entry = ACTIVE_SESSION_CACHE.get(session_id)
    if not entry:
        raise ValueError("로드된 세션을 찾을 수 없습니다. 세션을 다시 불러와주세요.")

    p = dict(cur_params)
    sig_keys = (
        "profile_id", "fx", "fy", "k1", "k2", "cx", "cy",
        "pitch_deg", "yaw_deg", "roll_deg", "cam_z", "cam_x",
        "pitch_trim", "yaw_trim", "min_v_px", "bumper_v_edge", "bumper_v_arch",
        "default_steer_ratio", "camera_latency_ms", "sas_offset_deg",
        "wheel_diff_weight_pct", "wheelbase_m", "effective_rear_track_m",
    )
    sig = "|".join(f"{float(p.get(k, 0.0)):.5f}" if k != "profile_id" else str(p.get(k, "de22ev")) for k in sig_keys)
    v2_cache = entry.setdefault("v2_cache", {})
    if sig in v2_cache:
        return v2_cache[sig]

    pre = _prepare_session_precomp(entry)
    pid = str(p.get("profile_id", "de22ev"))
    prof = PROFILES.get(pid, PROFILES["de22ev"])

    sr = float(p.get("default_steer_ratio", prof["default_steer_ratio"]))
    lat_ms = float(p.get("camera_latency_ms", 60.0))
    sas_off = float(p.get("sas_offset_deg", 0.0))
    px, py, ppsi, pcum, rev, gears, spds, sases, tail_cuts = _integrate_odom_v2_py(
        pre, p, sr, lat_ms, sas_off
    )
    n_fr = len(px)
    if n_fr == 0:
        raise ValueError("세션 프레임이 비어 있습니다.")

    cx_m = 0.5 * (float(np.min(px)) + float(np.max(px)))
    cy_m = 0.5 * (float(np.min(py)) + float(np.max(py)))
    span = max(float(np.max(px) - np.min(px)), float(np.max(py) - np.min(py))) + 7.0
    ms = 480
    res = max(0.025, span / float(ms))
    ox_m = cx_m - 0.5 * ms * res
    oy_m = cy_m - 0.5 * ms * res

    opt_p = {
        "fx": float(p.get("fx", prof["fx"])),
        "fy": float(p.get("fy", prof["fy"])),
        "k1": float(p.get("k1", prof["k1"])),
        "k2": float(p.get("k2", prof["k2"])),
        "cx": float(p.get("cx", prof["cx"])),
        "cy": float(p.get("cy", prof["cy"])),
        "pitch_deg": float(p.get("pitch_deg", prof["pitch_deg"])) + float(p.get("pitch_trim", 0.0)),
        "yaw_deg": float(p.get("yaw_deg", prof["yaw_deg"])) + float(p.get("yaw_trim", 0.0)),
        "roll_deg": float(p.get("roll_deg", prof["roll_deg"])),
        "cam_z": float(p.get("cam_z", prof["cam_z"])),
        "cam_x": float(p.get("cam_x", prof["cam_x"])),
    }

    H, W = 56, 116
    ds_g = np.linspace(0.22, 1.85, H, dtype=np.float64)
    ys_g = np.linspace(-1.70, 1.70, W, dtype=np.float64)
    dg, yg = np.meshgrid(ds_g, ys_g, indexing="ij")
    u, v, val = project_ground_to_image_pts(dg.ravel(), yg.ravel(), opt_p)
    sx = (u - 640.0) / 640.0
    bump = float(p.get("bumper_v_edge", prof["bumper_v_edge"])) + float(p.get("bumper_v_arch", prof["bumper_v_arch"])) * (1.0 - sx * sx) - 4.0
    ok_g = (
        val
        & (u >= pre["valid_u_min"])
        & (u <= pre["valid_u_max"])
        & (v >= float(p.get("min_v_px", prof["min_v_px"])))
        & (v < bump)
    ).reshape(H, W)
    ux = (u * 0.25).reshape(H, W)
    vy = (v * 0.25).reshape(H, W)
    ix = np.clip(np.rint(ux).astype(np.int32), 0, 319)
    iy = np.clip(np.rint(vy).astype(np.int32), 0, 179)
    xv_p = opt_p["cam_x"] - dg
    yv_p = yg

    w_conf = (
        np.clip((dg - 0.22) / 0.14, 0.0, 1.0)
        * np.clip((1.85 - dg) / 0.45, 0.0, 1.0)
        * np.clip((1.70 - np.abs(yg)) / 0.35, 0.0, 1.0)
        * np.exp(-0.7 * ((dg - 0.65) / 0.65) ** 2)
    ).astype(np.float32)
    reg_mask = ok_g & (dg >= 0.28) & (dg <= 1.50) & (np.abs(yg) <= 1.35)

    m_hp = np.zeros((ms, ms), dtype=np.float32)
    m_w = np.zeros((ms, ms), dtype=np.float32)
    cur_x, cur_y, cur_psi = float(px[0]), float(py[0]), float(ppsi[0])
    last_fx, last_fy, last_fpsi = cur_x, cur_y, cur_psi

    poses_out: List[Dict[str, Any]] = []
    corrs: List[Tuple[float, float]] = []
    gray_arr = pre["gray"]
    val_arr = pre["valid"]
    inv_res = 1.0 / res
    prior_local = np.array([180.0, 180.0, 1200.0], dtype=np.float64)
    prior_global_psi = 3500.0

    for i in range(n_fr):
        if i > 0:
            ci_p, si_p = math.cos(float(ppsi[i - 1])), math.sin(float(ppsi[i - 1]))
            dxw = float(px[i] - px[i - 1])
            dyw = float(py[i] - py[i - 1])
            d_lx = ci_p * dxw + si_p * dyw
            d_ly = -si_p * dxw + ci_p * dyw
            dp = float(ppsi[i] - ppsi[i - 1])
            cm, sm = math.cos(cur_psi + 0.5 * dp), math.sin(cur_psi + 0.5 * dp)
            cur_x += cm * d_lx - sm * d_ly
            cur_y += sm * d_lx + cm * d_ly
            cur_psi += dp

        dm = math.hypot(cur_x - last_fx, cur_y - last_fy)
        dy_deg = abs(math.degrees(cur_psi - last_fpsi))
        is_kf = (i == 0) or (float(spds[i]) >= 0.22 and (dm >= 0.08 or dy_deg >= 1.2))
        if is_kf:
            pgray = _bilinear_sample(gray_arr[i], ux.ravel(), vy.ravel()).reshape(H, W)
            php = (pgray - _box_blur_2d(pgray, 4)).astype(np.float32)
            pmask = ok_g & val_arr[i, iy, ix] & (pgray < 0.88)

            if i > 0:
                rm = reg_mask & pmask
                xv_r = xv_p[rm][::2]
                yv_r = yv_p[rm][::2]
                g_r = php[rm][::2]
                if len(xv_r) >= 100:
                    interior = _erode_mask_2px(m_w, 0.30)
                    gy_m, gx_m = np.gradient(m_hp)
                    bx, by, bpsi = cur_x, cur_y, cur_psi
                    can_psi_i = float(ppsi[i])
                    best_x, best_y, best_psi = bx, by, bpsi
                    for _ in range(8):
                        c, s = math.cos(best_psi), math.sin(best_psi)
                        wx = best_x + c * xv_r - s * yv_r
                        wy = best_y + s * xv_r + c * yv_r
                        mx = (wx - ox_m) * inv_res
                        my = (wy - oy_m) * inv_res
                        inb = (mx >= 3.0) & (mx <= ms - 4.0) & (my >= 3.0) & (my <= ms - 4.0)
                        if np.count_nonzero(inb) < 80:
                            break
                        mxi, myi = mx[inb], my[inb]
                        x0 = np.floor(mxi).astype(np.int32)
                        y0 = np.floor(myi).astype(np.int32)
                        okm = interior[y0, x0]
                        if np.count_nonzero(okm) < 80:
                            break
                        x0, y0 = x0[okm], y0[okm]
                        fxw = (mxi[okm] - x0).astype(np.float32)
                        fyw = (myi[okm] - y0).astype(np.float32)
                        w00 = (1.0 - fyw) * (1.0 - fxw)
                        w10 = (1.0 - fyw) * fxw
                        w01 = fyw * (1.0 - fxw)
                        w11 = fyw * fxw
                        mg = w00 * m_hp[y0, x0] + w10 * m_hp[y0, x0 + 1] + w01 * m_hp[y0 + 1, x0] + w11 * m_hp[y0 + 1, x0 + 1]
                        gx = (w00 * gx_m[y0, x0] + w10 * gx_m[y0, x0 + 1] + w01 * gx_m[y0 + 1, x0] + w11 * gx_m[y0 + 1, x0 + 1]) * inv_res
                        gy = (w00 * gy_m[y0, x0] + w10 * gy_m[y0, x0 + 1] + w01 * gy_m[y0 + 1, x0] + w11 * gy_m[y0 + 1, x0 + 1]) * inv_res

                        gmag = np.hypot(gx, gy)
                        gs = g_r[inb][okm]
                        res_v = mg - gs
                        abs_r = np.abs(res_v)
                        huber = np.where(abs_r < 0.05, 1.0, 0.05 / np.maximum(abs_r, 1e-4))
                        wt_p = huber * np.clip(gmag / 0.25, 0.0, 1.0)
                        if float(np.sum(wt_p)) < 15.0:
                            break
                        xvs = xv_r[inb][okm]
                        yvs = yv_r[inb][okm]
                        dwx_dp = -s * xvs - c * yvs
                        dwy_dp = c * xvs - s * yvs
                        J = np.stack([gx, gy, gx * dwx_dp + gy * dwy_dp], axis=1).astype(np.float64)
                        JW = J * wt_p[:, None]
                        Hmat = JW.T @ J + np.diag(prior_local)
                        Hmat[2, 2] += prior_global_psi
                        delta_can = np.array([best_x - bx, best_y - by, best_psi - bpsi], dtype=np.float64)
                        rhs = -(JW.T @ res_v.astype(np.float64)) - prior_local * delta_can
                        rhs[2] -= prior_global_psi * (best_psi - can_psi_i)
                        step = np.linalg.solve(Hmat, rhs)
                        best_x += float(np.clip(step[0], -0.03, 0.03))
                        best_y += float(np.clip(step[1], -0.03, 0.03))
                        best_psi += float(np.clip(step[2], -0.01, 0.01))
                        best_psi = float(np.clip(best_psi, can_psi_i - math.radians(1.5), can_psi_i + math.radians(1.5)))
                        if math.hypot(step[0], step[1]) < 0.001 and abs(step[2]) < 0.0003:
                            break
                    dcorr = math.hypot(best_x - bx, best_y - by)
                    dpcorr = abs(best_psi - bpsi)
                    if dcorr < 0.14 and dpcorr < math.radians(4.0):
                        cur_x, cur_y, cur_psi = best_x, best_y, best_psi
                        corrs.append((dcorr * 100.0, math.degrees(dpcorr)))

            c, s = math.cos(cur_psi), math.sin(cur_psi)
            wx = cur_x + c * xv_p - s * yv_p
            wy = cur_y + s * xv_p + c * yv_p
            mi = np.rint((wx - ox_m) * inv_res).astype(np.int32)
            mj = np.rint((wy - oy_m) * inv_res).astype(np.int32)
            ok = pmask & (mi >= 0) & (mi < ms) & (mj >= 0) & (mj < ms) & (w_conf > 0.04)
            mi_o, mj_o = mi[ok], mj[ok]
            ow = m_w[mj_o, mi_o]
            wt_s = w_conf[ok]
            if int(gears[i]) == 5:
                wt_s = np.where(ow > 0.35, 0.0, wt_s * 0.5)
            nz = wt_s > 1e-4
            if np.any(nz):
                mi_o, mj_o, ow, wt_s = mi_o[nz], mj_o[nz], ow[nz], wt_s[nz]
                a = wt_s / np.maximum(ow + wt_s, 1e-4)
                m_hp[mj_o, mi_o] = m_hp[mj_o, mi_o] * (1.0 - a) + php[ok][nz].astype(np.float32) * a
                m_w[mj_o, mi_o] = np.minimum(ow + wt_s, 3.0)
            last_fx, last_fy, last_fpsi = cur_x, cur_y, cur_psi

        poses_out.append({
            "x": round(cur_x, 5),
            "y": round(cur_y, 5),
            "psi": round(cur_psi, 5),
            "cumDist": round(float(pcum[i]), 4),
            "revCount": int(rev[i]),
            "gear": int(gears[i]),
            "speedKph": round(float(spds[i]), 3),
            "sasDeg": round(float(sases[i]), 2),
        })

    result = {
        "poses": poses_out,
        "stats": {
            "elapsed_ms": round((time.perf_counter() - t0) * 1000.0, 1),
            "reg_keyframes": len(corrs),
            "mean_corr_cm": round(float(np.mean([c[0] for c in corrs])), 2) if corrs else 0.0,
            "mean_corr_deg": round(float(np.mean([c[1] for c in corrs])), 2) if corrs else 0.0,
            "tail_cut_samples": int(tail_cuts),
            "end_psi_deg": round(math.degrees(cur_psi), 1),
            "can_end_psi_deg": round(math.degrees(float(ppsi[-1])), 1),
        },
    }
    with CACHE_LOCK:
        if len(v2_cache) > 6:
            v2_cache.clear()
        v2_cache[sig] = result
    return result


HTML_STUDIO = r"""<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>VAV Calibration Studio — Eye &amp; Session BEV Tuner</title>
<style>
:root {
  --bg: #0B0E14;
  --panel: #121721;
  --panel-alt: #161D2A;
  --border: #222B3A;
  --border-hi: #334155;
  --text: #E6EDF5;
  --muted: #8B9BB0;
  --dim: #5B6B82;
  --accent: #23E4C5;
  --accent-dim: rgba(35, 228, 197, 0.14);
  --warn: #F59E0B;
  --err: #F87171;
  --ok: #4ADE80;
  --mono: "JetBrains Mono", "Consolas", "Courier New", monospace;
  --sans: "Pretendard", "Malgun Gothic", -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
}
* { box-sizing: border-box; }
html, body {
  margin: 0; padding: 0; height: 100%; overflow: hidden;
  background: var(--bg); color: var(--text);
  font-family: var(--sans); font-size: 13px; line-height: 1.35;
}
.app {
  display: grid;
  grid-template-rows: auto 1fr;
  height: 100vh;
}
.topbar {
  display: flex; align-items: center; gap: 6px;
  padding: 6px 10px;
  background: var(--panel); border-bottom: 1px solid var(--border);
  min-height: 44px; flex-wrap: wrap;
}
.brand {
  display: flex; align-items: center; gap: 7px;
  font-weight: 700; font-size: 13.5px; letter-spacing: -0.01em;
  padding-right: 8px; border-right: 1px solid var(--border);
}
.brand-dot {
  width: 9px; height: 9px; border-radius: 2px; background: var(--accent);
}
.tabs {
  display: inline-flex; background: var(--bg); border: 1px solid var(--border); border-radius: 6px; padding: 2px;
}
.tab {
  border: 0; background: transparent; color: var(--muted);
  padding: 5px 11px; border-radius: 4px; font-size: 12px; font-weight: 600; cursor: pointer;
}
.tab.active {
  background: var(--panel-alt); color: var(--text); box-shadow: inset 0 0 0 1px var(--border-hi);
}
.sep { width: 1px; height: 22px; background: var(--border); flex-shrink: 0; }
.spacer { flex: 1; }
select, input[type="text"], input[type="number"] {
  background: var(--bg); color: var(--text); border: 1px solid var(--border);
  border-radius: 5px; padding: 4px 8px; font-size: 12px; font-family: var(--sans);
}
input[type="number"] { font-family: var(--mono); font-variant-numeric: tabular-nums; }
.btn {
  border: 1px solid var(--border-hi); background: var(--panel-alt); color: var(--text);
  border-radius: 5px; padding: 5px 10px; font-size: 12px; font-weight: 600; cursor: pointer;
}
.btn:hover { border-color: var(--accent); color: var(--accent); }
.btn-accent {
  background: var(--accent-dim); border-color: var(--accent); color: var(--accent);
}
.btn-accent:hover { background: rgba(35, 228, 197, 0.24); }
.btn-warn {
  border-color: var(--warn); color: var(--warn); background: rgba(245, 158, 11, 0.1);
}
.btn-sm { padding: 3px 7px; font-size: 11px; }

.workspace {
  display: grid;
  grid-template-columns: 1fr 390px;
  min-height: 0;
}
.stage {
  position: relative;
  display: flex; flex-direction: column; min-width: 0; min-height: 0;
  padding: 10px 12px; gap: 10px; overflow: hidden;
}
.canvas-pair {
  display: grid;
  grid-template-columns: minmax(0, 1.55fr) minmax(0, 1fr);
  gap: 10px; flex: 1; min-height: 0;
}
.pane {
  display: flex; flex-direction: column;
  background: var(--panel); border: 1px solid var(--border); border-radius: 7px;
  overflow: hidden; min-height: 0;
}
.pane-hdr {
  display: flex; align-items: center; justify-content: space-between; gap: 8px;
  padding: 7px 10px; border-bottom: 1px solid var(--border); background: var(--panel-alt);
  font-size: 12px; font-weight: 600;
}
.pane-sub { color: var(--muted); font-family: var(--mono); font-size: 11px; font-weight: 400; }
.pane-body {
  position: relative; flex: 1; min-height: 0;
  display: flex; align-items: center; justify-content: center;
  background: #080B10; overflow: hidden;
  container-type: size;
}
.cam-wrap {
  position: relative;
  width: min(100cqw, calc(100cqh * 16 / 9));
  height: min(100cqh, calc(100cqw * 9 / 16));
  max-width: 100%; max-height: 100%;
  aspect-ratio: 16 / 9;
}
.bev-wrap {
  position: relative;
  width: min(100cqw, calc(100cqh * 8 / 9));
  height: min(100cqh, calc(100cqw * 9 / 8));
  max-width: 100%; max-height: 100%;
  aspect-ratio: 8 / 9;
}
.cam-wrap canvas, .bev-wrap canvas {
  position: absolute; inset: 0; width: 100%; height: 100%; display: block;
}
.hud-strip {
  display: flex; align-items: center; justify-content: space-between; gap: 12px;
  padding: 6px 10px; background: var(--panel); border: 1px solid var(--border); border-radius: 6px;
  font-family: var(--mono); font-size: 11px; color: var(--muted); font-variant-numeric: tabular-nums;
}
.hud-strip strong { color: var(--text); }
.replay-bar {
  display: none; align-items: center; gap: 10px;
  padding: 7px 10px; background: var(--panel); border: 1px solid var(--border); border-radius: 6px;
}
.replay-bar.visible { display: flex; }
.replay-bar input[type="range"] { flex: 1; accent-color: var(--accent); }

.inspector {
  background: var(--panel); border-left: 1px solid var(--border);
  overflow-y: auto; padding: 10px; display: flex; flex-direction: column; gap: 8px;
}
.sec {
  border: 1px solid var(--border); border-radius: 6px; background: var(--bg);
}
.sec summary {
  display: flex; align-items: center; justify-content: space-between;
  padding: 7px 9px; cursor: pointer; font-size: 12px; font-weight: 700;
  background: var(--panel-alt); border-radius: 5px; list-style: none; user-select: none;
}
.sec[open] summary { border-bottom: 1px solid var(--border); border-radius: 5px 5px 0 0; }
.sec-body { padding: 8px 9px; display: flex; flex-direction: column; gap: 7px; }
.ctrl {
  display: grid;
  grid-template-columns: 1fr auto;
  grid-template-rows: auto auto;
  gap: 3px 6px;
  align-items: center;
}
.ctrl-lbl { font-size: 11px; color: var(--muted); }
.ctrl-val {
  display: inline-flex; align-items: center; gap: 3px;
}
.ctrl-val input[type="number"] {
  width: 68px; padding: 2px 5px; font-size: 11px; text-align: right;
}
.ctrl-rng {
  grid-column: 1 / -1; width: 100%; accent-color: var(--accent); height: 14px; margin: 0; cursor: pointer;
}
.tog-row {
  display: flex; align-items: center; justify-content: space-between; font-size: 11.5px; color: var(--muted);
}
.tog-row input[type="checkbox"] { accent-color: var(--accent); cursor: pointer; }
.pin-list {
  max-height: 150px; overflow-y: auto; display: flex; flex-direction: column; gap: 4px;
}
.pin-item {
  display: grid; grid-template-columns: 22px 1fr 1fr 22px; gap: 4px; align-items: center;
  padding: 3px 4px; background: var(--panel); border: 1px solid var(--border); border-radius: 4px;
  font-family: var(--mono); font-size: 11px;
}
.pin-item input { width: 100%; padding: 2px 4px; font-size: 11px; text-align: right; }
.pin-badge {
  color: var(--warn); font-weight: 700; text-align: center;
}
.helper-steps {
  display: grid; grid-template-columns: repeat(3, 1fr); gap: 4px;
}
.helper-pill {
  border: 1px solid var(--border-hi); background: var(--panel); color: var(--muted);
  border-radius: 4px; padding: 4px 5px; font-size: 11px; font-weight: 600;
  cursor: pointer; text-align: center; white-space: nowrap; overflow: hidden; text-overflow: ellipsis;
}
.helper-pill:hover { border-color: var(--accent); color: var(--text); }
.helper-pill.active {
  background: var(--accent-dim); border-color: var(--accent); color: var(--accent);
}
.helper-card {
  background: var(--panel); border: 1px solid var(--border-hi); border-radius: 5px;
  padding: 8px 9px; font-size: 11.5px; line-height: 1.45; display: flex; flex-direction: column; gap: 6px;
}
.helper-title {
  font-weight: 700; font-size: 12px; color: var(--text);
  display: flex; align-items: center; justify-content: space-between;
}
.helper-row { color: var(--muted); }
.helper-row strong { color: var(--text); }
.helper-swatch {
  display: inline-block; width: 12px; height: 3px; border-radius: 2px;
  vertical-align: middle; margin: 0 3px 1px 0;
}
.helper-warn {
  background: rgba(245, 158, 11, 0.10); border-left: 2px solid var(--warn);
  padding: 4px 7px; border-radius: 3px; color: #FCD34D; font-size: 11px;
}
.helper-nav {
  display: flex; gap: 5px; justify-content: space-between; align-items: center;
}
.ctrl.helper-hi {
  background: rgba(35, 228, 197, 0.08);
  border-left: 2px solid var(--accent);
  padding: 3px 5px; margin: 0 -5px; border-radius: 4px;
}
.ctrl.helper-hi .ctrl-lbl { color: var(--accent); font-weight: 600; }
.mode-switch {
  display: inline-flex; background: var(--bg); border: 1px solid var(--border); border-radius: 6px; padding: 2px;
}
.mode-btn {
  border: 0; background: transparent; color: var(--muted);
  padding: 4px 9px; border-radius: 4px; font-size: 11.5px; font-weight: 700; cursor: pointer;
}
.mode-btn.active {
  background: var(--accent-dim); color: var(--accent); box-shadow: inset 0 0 0 1px var(--accent);
}
.algo-switch {
  display: inline-flex; background: var(--bg); border: 1px solid var(--border-hi); border-radius: 6px; padding: 2px; gap: 2px; flex-shrink: 0;
}
.algo-btn {
  border: 0; background: transparent; color: var(--muted);
  padding: 3px 9px; border-radius: 4px; font-size: 11.5px; font-weight: 700; cursor: pointer;
}
.algo-btn:hover { color: var(--text); }
.algo-btn.active {
  background: var(--accent-dim); color: var(--accent); box-shadow: inset 0 0 0 1px var(--accent);
}
.insp-top {
  display: flex; align-items: center; justify-content: space-between; gap: 6px;
  padding: 6px 8px; background: var(--bg); border: 1px solid var(--border); border-radius: 6px;
}
.wiz-steps {
  display: grid; grid-template-columns: repeat(4, 1fr); gap: 5px;
}
.wiz-pill {
  border: 1px solid var(--border-hi); background: var(--bg); color: var(--muted);
  border-radius: 6px; padding: 7px 4px; font-size: 11.5px; font-weight: 700;
  cursor: pointer; text-align: center; line-height: 1.2;
}
.wiz-pill:hover { border-color: var(--accent); color: var(--text); }
.wiz-pill.active {
  background: var(--accent-dim); border-color: var(--accent); color: var(--accent);
}
.wiz-card {
  background: var(--bg); border: 1px solid var(--border-hi); border-radius: 8px;
  padding: 12px; display: flex; flex-direction: column; gap: 10px;
  font-size: 13px; line-height: 1.5;
}
.wiz-title {
  font-size: 14.5px; font-weight: 700; color: var(--text);
  display: flex; align-items: center; justify-content: space-between; gap: 6px;
}
.wiz-goal {
  color: var(--text); background: var(--panel); border-radius: 6px;
  padding: 8px 10px; border: 1px solid var(--border); font-size: 12.5px;
}
.wiz-swatch {
  display: inline-block; width: 14px; height: 4px; border-radius: 2px;
  vertical-align: middle; margin: 0 4px 1px 0;
}
.wiz-auto-btn {
  width: 100%; padding: 10px 12px; border-radius: 7px; font-size: 13px; font-weight: 700;
  border: 1px solid var(--warn); background: rgba(245, 158, 11, 0.14); color: #FCD34D;
  cursor: pointer; text-align: center;
}
.wiz-auto-btn:hover { background: rgba(245, 158, 11, 0.25); }
.wiz-act-grid {
  display: grid; grid-template-columns: 1fr 1fr; gap: 6px;
}
.wiz-act {
  min-height: 38px; padding: 6px 8px; border-radius: 6px;
  border: 1px solid var(--border-hi); background: var(--panel-alt); color: var(--text);
  font-size: 12px; font-weight: 600; cursor: pointer; text-align: center; line-height: 1.25;
}
.wiz-act:hover { border-color: var(--accent); color: var(--accent); background: rgba(35, 228, 197, 0.08); }
.wiz-sliders {
  display: flex; flex-direction: column; gap: 8px;
  padding-top: 8px; border-top: 1px solid var(--border);
}
.wiz-sliders .ctrl-lbl { font-size: 12px; color: var(--text); font-weight: 600; }
.wiz-note {
  background: rgba(245, 158, 11, 0.09); border-left: 3px solid var(--warn);
  padding: 6px 9px; border-radius: 4px; color: #FDE68A; font-size: 12px;
}
.wiz-nav {
  display: flex; justify-content: space-between; align-items: center; gap: 6px;
  padding-top: 6px; border-top: 1px solid var(--border);
}
.pick-banner {
  position: absolute; top: 10px; left: 50%; transform: translateX(-50%); z-index: 20;
  display: flex; align-items: center; gap: 10px; max-width: 94%;
  padding: 8px 14px; border-radius: 8px;
  background: rgba(11, 14, 20, 0.94); border: 1.5px solid var(--warn);
  box-shadow: 0 8px 24px rgba(0, 0, 0, 0.55);
  color: #FDE68A; font-size: 13px; font-weight: 700; white-space: nowrap;
}
.status-msg {
  font-size: 11px; color: var(--accent); font-family: var(--mono);
  overflow: hidden; text-overflow: ellipsis; max-width: 190px; white-space: nowrap;
}
.load-prog-wrap {
  height: 3px; width: 100%; background: var(--border); border-radius: 2px; overflow: hidden; flex-shrink: 0;
}
.load-prog-bar {
  height: 100%; width: 0%; background: var(--accent); transition: width 0.08s linear;
}
.magic-box {
  display: flex; flex-direction: column; gap: 6px;
  padding: 9px; border-radius: 8px;
  background: linear-gradient(145deg, rgba(35, 228, 197, 0.09), rgba(245, 158, 11, 0.07));
  border: 1px solid var(--border-hi);
}
.magic-box-title {
  font-size: 11px; font-weight: 700; color: var(--muted);
  display: flex; align-items: center; justify-content: space-between;
}
.magic-btn-auto {
  width: 100%; padding: 10px 12px; border-radius: 7px;
  border: 1.5px solid var(--accent); background: rgba(35, 228, 197, 0.16); color: #A7F3D0;
  font-size: 13px; font-weight: 800; cursor: pointer; text-align: center;
}
.magic-btn-auto:hover:not(:disabled) { background: rgba(35, 228, 197, 0.28); color: #FFF; }
.magic-btn-auto:disabled { opacity: 0.6; cursor: wait; }
.magic-btn-ab {
  width: 100%; padding: 9px 12px; border-radius: 7px;
  border: 1.5px solid var(--warn); background: rgba(245, 158, 11, 0.14); color: #FDE68A;
  font-size: 13px; font-weight: 800; cursor: pointer; text-align: center;
}
.magic-btn-ab:hover { background: rgba(245, 158, 11, 0.26); color: #FFF; }
.magic-summary {
  background: rgba(11, 14, 20, 0.88); border: 1px solid rgba(35, 228, 197, 0.45);
  border-radius: 6px; padding: 8px; font-size: 11.5px; line-height: 1.45;
  display: flex; flex-direction: column; gap: 5px;
}
.magic-summary-top {
  display: flex; align-items: center; justify-content: space-between; font-weight: 700; color: var(--accent);
}
.diff-chips { display: flex; flex-wrap: wrap; gap: 4px; }
.diff-chip {
  font-family: var(--mono); font-size: 10.5px; padding: 2px 6px; border-radius: 4px;
  background: var(--panel-alt); border: 1px solid var(--border-hi); color: var(--text);
}

.ab-overlay {
  position: absolute; inset: 0; z-index: 30;
  background: rgba(11, 14, 20, 0.97);
  display: flex; flex-direction: column; padding: 10px 12px; gap: 8px;
}
.ab-hdr {
  display: flex; align-items: center; justify-content: space-between; gap: 8px; flex-wrap: wrap;
  padding: 7px 10px; background: var(--panel); border: 1px solid var(--border-hi); border-radius: 7px;
}
.ab-hdr-left { display: flex; align-items: center; gap: 8px; flex-wrap: wrap; min-width: 0; }
.ab-badge {
  padding: 3px 8px; border-radius: 5px; font-family: var(--mono); font-size: 11.5px; font-weight: 700;
  background: var(--accent-dim); color: var(--accent); border: 1px solid var(--accent);
}
.ab-title { font-size: 13px; font-weight: 800; color: var(--text); }
.ab-guide { font-size: 12px; color: #FDE68A; }
.ab-hdr-right { display: flex; align-items: center; gap: 6px; flex-wrap: wrap; }
.ab-vp-pills {
  display: inline-flex; background: var(--bg); border: 1px solid var(--border); border-radius: 5px; padding: 2px; gap: 2px;
}
.ab-vp-btn {
  border: 0; background: transparent; color: var(--muted);
  padding: 3px 8px; border-radius: 4px; font-size: 11px; font-weight: 600; cursor: pointer;
}
.ab-vp-btn.active { background: var(--panel-alt); color: var(--accent); box-shadow: inset 0 0 0 1px var(--border-hi); }
.ab-grid {
  flex: 1; min-height: 0;
  display: grid; grid-template-columns: 1fr 1fr; grid-template-rows: 1fr 1fr; gap: 10px;
}
.ab-card {
  display: flex; flex-direction: column; min-width: 0; min-height: 0;
  background: var(--panel); border: 1.5px solid var(--border-hi); border-radius: 8px;
  overflow: hidden; cursor: pointer; transition: border-color 0.12s, box-shadow 0.12s;
}
.ab-card:hover { border-color: var(--accent); box-shadow: 0 0 0 1px var(--accent); }
.ab-card-hdr {
  display: flex; align-items: center; justify-content: space-between; gap: 8px;
  padding: 6px 10px; background: var(--panel-alt); border-bottom: 1px solid var(--border);
  font-size: 12px;
}
.ab-card-lbl { font-weight: 800; color: var(--accent); font-family: var(--mono); }
.ab-card-desc { color: var(--text); font-weight: 600; font-size: 11.5px; }
.ab-card-body {
  flex: 1; min-height: 0; display: flex; align-items: center; justify-content: center;
  background: #080B10; overflow: hidden; padding: 4px;
}
.ab-card-body canvas {
  max-width: 100%; max-height: 100%; width: auto; height: auto; aspect-ratio: 8 / 9; display: block;
}
.magic-btn-nudge {
  width: 100%; padding: 10px 12px; border-radius: 7px;
  border: 1.5px solid #FB923C; background: rgba(251, 146, 60, 0.16); color: #FED7AA;
  font-size: 13px; font-weight: 800; cursor: pointer; text-align: center;
}
.magic-btn-nudge:hover { background: rgba(251, 146, 60, 0.28); color: #FFF; }
.nudge-bar {
  display: flex; flex-direction: column; gap: 6px;
  padding: 8px 10px; background: #141B27;
  border: 1.5px solid #FB923C; border-radius: 7px;
}
.nudge-row {
  display: flex; align-items: center; gap: 6px; flex-wrap: wrap;
}
.nudge-badge {
  padding: 2px 8px; border-radius: 4px; font-size: 11.5px; font-weight: 800;
  background: rgba(251, 146, 60, 0.18); color: #FDBA74; border: 1px solid #FB923C;
}
.nudge-val {
  min-width: 96px; text-align: center; font-family: var(--mono); font-size: 12.5px;
  font-weight: 800; color: #FDE68A; background: var(--bg); padding: 3px 8px;
  border-radius: 5px; border: 1px solid var(--border-hi);
}
.nudge-sub-val {
  min-width: 58px; text-align: center; font-family: var(--mono); font-size: 11px; color: var(--text);
}
.nudge-result {
  font-size: 11.5px; color: var(--accent); font-family: var(--mono);
  padding: 4px 8px; background: rgba(35, 228, 197, 0.08); border-radius: 4px;
  border-left: 3px solid var(--accent);
}
.hidden { display: none !important; }
</style>
</head>
<body>
<div class="app">
  <header class="topbar">
    <div class="brand">
      <span class="brand-dot"></span>
      <span>VAV Studio</span>
    </div>

    <div class="tabs">
      <button class="tab active" id="tabSingle" onclick="switchTab('single')">1. 광학 보정</button>
      <button class="tab" id="tabReplay" onclick="switchTab('replay')">2. CAN 리플레이</button>
    </div>

    <select id="presetSelect" title="차량 기본 프로파일">
      <option value="de22ev">Kia Niro EV (DE22EV)</option>
      <option value="ikpe2">Genesis G70 (IKPE2)</option>
        <option value="cn7">Hyundai Avante CN7 (2020)</option>
    </select>

    <select id="scanSelect" style="max-width: 200px;" title="로컬/USB 세션, MP4+CAN 페어 또는 샘플 선택">
      <option value="">로컬 스캔 목록...</option>
    </select>
    <button class="btn" onclick="loadSelectedScan()">불러오기</button>

    <button class="btn" onclick="document.getElementById('fileImgInput').click()" title="이미지/RAW/MP4 직접 열기">파일</button>
    <input id="fileImgInput" type="file" accept=".jpg,.jpeg,.png,.bmp,.bin,.mp4,.mov" class="hidden">

    <button class="btn" onclick="togglePairModal()" title="MP4 + telemetry.csv 직접 열기">MP4+CAN</button>
    <input id="fileOvInput" type="file" accept=".json" class="hidden">

    <div class="spacer"></div>
    <span id="statusText" class="status-msg">준비 완료 (WebGL2)</span>

    <div class="mode-switch">
      <button class="mode-btn active" id="btnModeSimple" onclick="setUiMode('simple')">간편 보정</button>
      <button class="mode-btn" id="btnModeExpert" onclick="setUiMode('expert')">전문가 설정</button>
    </div>

    <button class="btn btn-accent" onclick="downloadOverride()" title="USB:\VAV_PROBE\cal_override.json 으로 저장">cal_override.json 저장</button>
  </header>

  <main class="workspace">
    <section class="stage">
      <div id="loadProgWrap" class="load-prog-wrap hidden"><div id="loadProgBar" class="load-prog-bar"></div></div>
      <div class="canvas-pair">
        <div class="pane">
          <div class="pane-hdr">
            <span>후방카메라 (1280&times;720)</span>
            <span class="pane-sub" id="camMetaText">합성 그리드 · 클릭 핀</span>
          </div>
          <div class="pane-body" id="camPaneBody">
            <div id="guidedPickBanner" class="pick-banner hidden">
              <span id="guidedPickText">1/4 클릭</span>
              <button class="btn btn-sm btn-warn" onclick="cancelGuidedPick()">취소</button>
            </div>
            <div class="cam-wrap">
              <canvas id="camBgCanvas" width="1280" height="720"></canvas>
              <canvas id="camOvCanvas" width="1280" height="720"></canvas>
            </div>
          </div>
        </div>

        <div class="pane">
          <div class="pane-hdr">
            <span style="white-space:nowrap;">BEV (640&times;720)</span>
            <div style="display:flex; align-items:center; gap:5px; white-space:nowrap;">
              <label class="tog-row" style="gap:3px; font-size:11px; color:var(--accent); cursor:pointer; white-space:nowrap;" title="2048 FBO + Bicubic + CAS 적응형 화질보간 (스튜디오 전용)">
                <input type="checkbox" id="chkEnhance" checked onchange="updateEnhanceLabel(); renderAll();">
                <span>&#10024; 보간</span>
              </label>
              <input id="rngEnhance" type="range" min="0" max="100" step="5" value="65" style="width:58px; accent-color:var(--accent);" title="화질보간 강도 (%)" oninput="updateEnhanceLabel(); renderAll();">
              <span id="lblEnhance" class="pane-sub" style="min-width:28px;">65%</span>
              <span class="pane-sub" id="bevMetaText" style="white-space:nowrap;">60fps&middot;2048</span>
            </div>
          </div>
          <div class="pane-body">
            <div class="bev-wrap">
              <canvas id="bevGlCanvas" width="640" height="720"></canvas>
              <canvas id="bevOvCanvas" width="640" height="720"></canvas>
            </div>
          </div>
        </div>
      </div>

      <div id="videoBar" class="replay-bar">
        <span class="pane-sub" style="color:var(--accent); font-weight:700;">MP4 프레임 선택</span>
        <button class="btn btn-sm" onclick="nudgeVideoSec(-0.5)">-0.5s</button>
        <input id="videoScrub" type="range" min="0" max="10" step="0.1" value="0">
        <button class="btn btn-sm" onclick="nudgeVideoSec(0.5)">+0.5s</button>
        <span id="videoTimeText" class="pane-sub" style="min-width:92px;">0.0s / 0.0s</span>
        <label class="tog-row" style="gap:5px; white-space:nowrap;">
          <input type="checkbox" id="chkSplitCrop" checked>
          <span>분할녹화 좌측 크롭</span>
        </label>
      </div>

      <div id="pairBar" class="replay-bar" style="gap:8px; flex-wrap:wrap;">
        <span class="pane-sub" style="color:var(--warn); font-weight:700;">MP4 + CAN 파일 페어 열기</span>
        <label class="btn btn-sm">녹화 .mp4 <input id="pairMp4Input" type="file" accept=".mp4,.mov" class="hidden"></label>
        <span id="pairMp4Name" class="pane-sub">선택 안됨</span>
        <label class="btn btn-sm">telemetry.csv <input id="pairTelInput" type="file" accept=".csv" class="hidden"></label>
        <span id="pairTelName" class="pane-sub">선택 안됨</span>
        <label class="btn btn-sm">probe_report.txt(선택) <input id="pairRepInput" type="file" accept=".txt" class="hidden"></label>
        <span id="pairRepName" class="pane-sub">자동 +350ms</span>
        <button class="btn btn-sm btn-accent" onclick="submitManualPair()">페어 불러오기</button>
        <button class="btn btn-sm" onclick="togglePairModal(false)">닫기</button>
      </div>

      <div id="replayBar" class="replay-bar">
        <button class="btn btn-sm" id="btnPlay" onclick="togglePlay()">&#9654; 재생</button>
        <button class="btn btn-sm" onclick="rebuildSessionMosaic()">모자이크 재합성</button>
        <div class="algo-switch" title="기존 개루프 V1 vs 새 폐루프 V2 합성 알고리즘 비교">
          <button class="algo-btn" id="btnAlgoV1" onclick="setSynthAlgo('v1')">기존 V1</button>
          <button class="algo-btn active" id="btnAlgoV2" onclick="setSynthAlgo('v2')">&#10024; 새 합성 V2</button>
        </div>
        <button class="btn btn-sm btn-warn" id="btnReplayNudge" onclick="toggleNudgeMode()">&#127919; 멈춘 시점 밀어서 맞추기</button>
        <input id="frameScrub" type="range" min="0" max="0" value="0">
        <span id="replayHud" class="pane-sub" style="min-width: 270px; text-align: right;">Frame 0/0 | -</span>
      </div>

      <div id="nudgeBar" class="nudge-bar hidden">
        <div class="nudge-row">
          <span class="nudge-badge">&#127919; 멈춘 시점 좌우 맞추기</span>
          <button class="btn btn-sm" id="btnJumpForward" onclick="jumpToForwardFrame()">&#9197; 전진(D) 시점으로</button>
          <span class="sep"></span>
          <button class="btn btn-sm" id="btnNudgeL5" onclick="nudgeShift(0, +0.05)">&#9664;&#9664; -5cm</button>
          <button class="btn btn-sm" id="btnNudgeL2" onclick="nudgeShift(0, +0.02)">&#9664; -2cm</button>
          <button class="btn btn-sm" id="btnNudgeL1" onclick="nudgeShift(0, +0.01)">&#9664; -1cm</button>
          <span class="nudge-val" id="nudgeLatVal">0.0 cm</span>
          <button class="btn btn-sm" id="btnNudgeR1" onclick="nudgeShift(0, -0.01)">+1cm &#9654;</button>
          <button class="btn btn-sm" id="btnNudgeR2" onclick="nudgeShift(0, -0.02)">+2cm &#9654;</button>
          <button class="btn btn-sm" id="btnNudgeR5" onclick="nudgeShift(0, -0.05)">+5cm &#9654;&#9654;</button>
          <div class="spacer"></div>
          <button class="btn btn-sm btn-accent" id="btnApplyNudge" onclick="applyNudgeOffset()">&#9989; 보정값에 반영</button>
          <button class="btn btn-sm" onclick="resetNudgeShift()">0 초기화</button>
          <button class="btn btn-sm" onclick="toggleNudgeMode(false)">닫기</button>
        </div>
        <div class="nudge-row" style="font-size:11.5px; color:var(--muted);">
          <span>앞뒤</span>
          <button class="btn btn-sm" onclick="nudgeShift(+0.02, 0)">-2cm</button>
          <span class="nudge-sub-val" id="nudgeLonVal">0.0cm</span>
          <button class="btn btn-sm" onclick="nudgeShift(-0.02, 0)">+2cm</button>
          <span class="sep"></span>
          <span>회전</span>
          <button class="btn btn-sm" onclick="nudgeRotate(-0.5)">&#8634; -0.5&deg;</button>
          <span class="nudge-sub-val" id="nudgeRotVal">0.0&deg;</span>
          <button class="btn btn-sm" onclick="nudgeRotate(+0.5)">&#8635; +0.5&deg;</button>
          <span class="sep"></span>
          <span>투명도</span>
          <input id="rngNudgeAlpha" type="range" min="0.40" max="1.00" step="0.05" value="0.75" style="width:76px;">
          <select id="selNudgeFreeze" title="비교할 배경 바닥 범위">
            <option value="prev_gear">전환 직전(R) 바닥 고정</option>
            <option value="prev_frame">직전 프레임까지 고정</option>
          </select>
          <label style="display:inline-flex; align-items:center; gap:4px; color:var(--text);">
            <input type="checkbox" id="chkNudgeLockLat" checked>
            <span>드래그 좌우만</span>
          </label>
          <label style="display:inline-flex; align-items:center; gap:4px; color:var(--muted);" title="체크 시 PC 리플레이용 지연(ms)도 같이 맞춤">
            <input type="checkbox" id="chkNudgeIncLat">
            <span>지연(ms) 포함</span>
          </label>
        </div>
        <div id="nudgeResultText" class="nudge-result hidden"></div>
      </div>

      <div class="hud-strip">
        <span id="hudLeft">Profile: <strong>de22ev</strong> | Effective Pitch: <strong>41.80&deg;</strong> | Effective Yaw: <strong>-0.19&deg;</strong> | Z: <strong>0.852m</strong> | X: <strong>-0.866m</strong></span>
        <span id="hudRight">W_bay: <strong>2.50m</strong> | Auto-Fit RMSE: <strong>-</strong></span>
      </div>

      <div id="abOverlay" class="ab-overlay hidden">
        <div class="ab-hdr">
          <div class="ab-hdr-left">
            <span class="ab-badge" id="abRoundBadge">1 / 6</span>
            <span class="ab-title" id="abTitle">바닥 거리 &amp; 확대 비율</span>
            <span class="ab-guide" id="abGuide">가장 덜 뭉개지고 주차선 폭이 자연스러운 화면 1장을 클릭하세요</span>
          </div>
          <div class="ab-hdr-right">
            <div class="ab-vp-pills" id="abVpPills">
              <button class="ab-vp-btn active" id="abVpRd" onclick="setAbViewpoint('rd')">R&rarr;D 전환</button>
              <button class="ab-vp-btn" id="abVpEnd" onclick="setAbViewpoint('end')">최종 주차</button>
              <button class="ab-vp-btn" id="abVpCur" onclick="setAbViewpoint('cur')">현재 위치</button>
            </div>
            <button class="btn btn-sm" id="abBtnPrev" onclick="prevAbRound()">&#8617; 이전 라운드</button>
            <button class="btn btn-sm" onclick="refineAbAgain()">&#128260; 더 미세하게</button>
            <button class="btn btn-sm btn-accent" onclick="closeAbTournament(true)">&#9989; 이 결과 확정</button>
            <button class="btn btn-sm" onclick="closeAbTournament(false)">닫기</button>
          </div>
        </div>
        <div class="ab-grid">
          <div class="ab-card" id="abCard0" onclick="pickAbCandidate(0)">
            <div class="ab-card-hdr"><span class="ab-card-lbl" id="abLbl0">A &middot; 현재 유지</span><span class="ab-card-desc" id="abDesc0">기준값</span></div>
            <div class="ab-card-body"><canvas id="abCanvas0" width="640" height="720"></canvas></div>
          </div>
          <div class="ab-card" id="abCard1" onclick="pickAbCandidate(1)">
            <div class="ab-card-hdr"><span class="ab-card-lbl" id="abLbl1">B</span><span class="ab-card-desc" id="abDesc1"></span></div>
            <div class="ab-card-body"><canvas id="abCanvas1" width="640" height="720"></canvas></div>
          </div>
          <div class="ab-card" id="abCard2" onclick="pickAbCandidate(2)">
            <div class="ab-card-hdr"><span class="ab-card-lbl" id="abLbl2">C</span><span class="ab-card-desc" id="abDesc2"></span></div>
            <div class="ab-card-body"><canvas id="abCanvas2" width="640" height="720"></canvas></div>
          </div>
          <div class="ab-card" id="abCard3" onclick="pickAbCandidate(3)">
            <div class="ab-card-hdr"><span class="ab-card-lbl" id="abLbl3">D</span><span class="ab-card-desc" id="abDesc3"></span></div>
            <div class="ab-card-body"><canvas id="abCanvas3" width="640" height="720"></canvas></div>
          </div>
        </div>
      </div>
    </section>

    <aside class="inspector">
      <div class="insp-top">
        <button class="btn btn-sm" id="btnUndo" onclick="undoLastChange()" disabled>&#8617; 방금 취소</button>
        <label class="tog-row" style="gap:5px; font-size:12px; color:var(--text);">
          <input type="checkbox" id="chkHelperOverlay" checked>
          <span>가이드 대조선</span>
        </label>
        <button class="btn btn-sm" onclick="resetAllToDefault()">초기화</button>
      </div>

      <div id="simpleWrap" style="display:flex; flex-direction:column; gap:8px;">
        <div class="magic-box">
          <div class="magic-box-title">
            <span>슬라이더 없는 스마트 보정</span>
            <span class="pane-sub">직접 밀어 맞추기 추천</span>
          </div>
          <button class="magic-btn-nudge" id="btnNudgeEntry" onclick="toggleNudgeMode(true)">&#127919; 멈춘 시점 좌우 밀어서 맞추기 (추천)</button>
          <button class="magic-btn-auto" id="btnAutoCalSession" onclick="runAutoCalibrateSession()">&#9889; 1. 영상+CAN 원클릭 자동 보정</button>
          <button class="magic-btn-ab" id="btnOpenAb" onclick="openAbTournament()">&#128065;&#65039; 2. 안과 시력검사식 4장 비교</button>
          <div id="autoCalSummary" class="magic-summary hidden"></div>
        </div>
        <div class="wiz-steps" id="wizStepPills"></div>
        <div class="wiz-card" id="wizCard"></div>
      </div>

      <div id="expertWrap" class="hidden" style="display:flex; flex-direction:column; gap:8px;">
        <div style="display:flex; gap:5px; flex-wrap:wrap;">
          <button class="btn btn-sm btn-warn" onclick="toggleNudgeMode(true)">&#127919; 시점 좌우 맞추기</button>
          <button class="btn btn-sm btn-accent" onclick="runAutoCalibrateSession()">&#9889; 원클릭 자동보정</button>
          <button class="btn btn-sm btn-warn" onclick="openAbTournament()">&#128065;&#65039; 4장 비교</button>
          <button class="btn btn-sm" onclick="document.getElementById('fileOvInput').click()">JSON 불러오기</button>
          <button class="btn btn-sm" onclick="copyJavaParams()">Java 복사</button>
          <button class="btn btn-sm" onclick="saveLocalOverride()">로컬 저장</button>
        </div>

      <details class="sec" id="secExtrinsicsDetails" open>
        <summary>
          <span>1. 장착 각도 &middot; 카메라 위치</span>
          <button class="btn btn-sm" onclick="event.stopPropagation(); resetSection('extrinsics')">초기화</button>
        </summary>
        <div class="sec-body" id="secExtrinsics"></div>
      </details>

      <details class="sec" id="secIntrinsicsDetails" open>
        <summary>
          <span>2. 렌즈 내부 (Kannala-Brandt)</span>
          <button class="btn btn-sm" onclick="event.stopPropagation(); resetSection('intrinsics')">초기화</button>
        </summary>
        <div class="sec-body" id="secIntrinsics"></div>
      </details>

      <details class="sec" id="secMaskDetails" open>
        <summary>
          <span>3. 범퍼 &middot; 시야 마스킹 &amp; 기준선</span>
          <button class="btn btn-sm" onclick="event.stopPropagation(); resetSection('mask')">초기화</button>
        </summary>
        <div class="sec-body" id="secMask">
          <div id="secMaskSliders"></div>
          <label class="tog-row">
            <span>PGS 가이드라인 마스킹 미리보기</span>
            <input type="checkbox" id="chkPgsMask" checked>
          </label>
          <label class="tog-row">
            <span>실시간 후방 웨지 (리플레이 탭)</span>
            <input type="checkbox" id="chkLiveWedge" checked>
          </label>
          <label class="tog-row">
            <span>Before(기본값) / After(현재값) 분할 비교</span>
            <input type="checkbox" id="chkSplitCompare">
          </label>
          <div class="ctrl hidden" id="splitPosCtrl">
            <span class="ctrl-lbl">분할 커튼 위치</span>
            <span class="ctrl-val"><input type="number" id="numSplitPos" value="0.50" step="0.02" min="0.05" max="0.95"></span>
            <input class="ctrl-rng" type="range" id="rngSplitPos" min="0.05" max="0.95" step="0.01" value="0.50">
          </div>
        </div>
      </details>

      <details class="sec" id="secOdomDetails">
        <summary>
          <span>4. 오도메트리 &middot; 합성 (세션 리플레이)</span>
          <button class="btn btn-sm" onclick="event.stopPropagation(); resetSection('odom')">초기화</button>
        </summary>
        <div class="sec-body" id="secOdom"></div>
      </details>

      <details class="sec" id="secBodyDetails">
        <summary>
          <span>5. 차체 제원 (차량 오버레이)</span>
          <button class="btn btn-sm" onclick="event.stopPropagation(); resetSection('body')">초기화</button>
        </summary>
        <div class="sec-body" id="secBody"></div>
      </details>

      <details class="sec" open>
        <summary>
          <span>6. Auto-Fit 제어점 (클릭 정밀 보정)</span>
          <button class="btn btn-sm" onclick="event.stopPropagation(); clearPins()">비우기</button>
        </summary>
        <div class="sec-body">
          <label class="tog-row">
            <span>원본 카메라 클릭으로 핀 찍기 활성화</span>
            <input type="checkbox" id="chkPinMode" checked>
          </label>
          <div style="display:flex; gap:5px; flex-wrap:wrap;">
            <button class="btn btn-sm" onclick="addPresetStallPins()">2.5m 주차칸 6점 템플릿</button>
            <button class="btn btn-sm btn-warn" onclick="runAutoFit()">Auto-Fit 최적화</button>
          </div>
          <div style="display:flex; gap:10px; font-size:11px; color:var(--muted);">
            <label><input type="checkbox" id="chkLockCamZ" checked> CAM_Z 고정</label>
            <label><input type="checkbox" id="chkLockDistortion"> K1/K2 고정</label>
          </div>
          <div class="pin-list" id="pinList"></div>
        </div>
      </details>
      </div>
    </aside>
  </main>
</div>

<script>
const CONTROL_DEFS = {
  extrinsics: [
    { key: 'pitch_deg',  label: 'Pitch (카메라 내림각 °)', min: 5,    max: 65,   step: 0.05, dec: 2 },
    { key: 'yaw_deg',    label: 'Yaw (좌우 설치각 °)',     min: -15,  max: 15,   step: 0.05, dec: 2 },
    { key: 'roll_deg',   label: 'Roll (수평 기울기 °)',    min: -10,  max: 10,   step: 0.05, dec: 2 },
    { key: 'cam_z',      label: 'CAM_Z (렌즈 높이 m)',     min: 0.35, max: 1.80, step: 0.005, dec: 3 },
    { key: 'cam_x',      label: 'CAM_X (후축→렌즈 m)',    min: -1.80,max: -0.35,step: 0.005, dec: 3 },
    { key: 'pitch_trim', label: '대시보드 Pitch Trim (°)', min: -4.0, max: 4.0,  step: 0.5,  dec: 1 },
    { key: 'yaw_trim',   label: '대시보드 Yaw Trim (°)',   min: -3.0, max: 3.0,  step: 0.5,  dec: 1 },
  ],
  intrinsics: [
    { key: 'fx', label: 'FX (수평 초점 px)', min: 220, max: 1000, step: 1.0,   dec: 2 },
    { key: 'fy', label: 'FY (수직 초점 px)', min: 200, max: 1000, step: 1.0,   dec: 2 },
    { key: 'k1', label: 'K1 (렌즈 왜곡 1차)', min: -0.5,max: 0.5,  step: 0.002, dec: 4 },
    { key: 'k2', label: 'K2 (렌즈 왜곡 2차)', min: -0.5,max: 0.5,  step: 0.002, dec: 4 },
    { key: 'cx', label: 'CX (광학 중심 X)',   min: 440, max: 840,  step: 0.5,   dec: 1 },
    { key: 'cy', label: 'CY (광학 중심 Y)',   min: 200, max: 520,  step: 0.5,   dec: 1 },
  ],
  mask: [
    { key: 'min_v_px',      label: '수평선 상단 컷 (minVPx)',   min: 140, max: 480, step: 2,   dec: 0 },
    { key: 'bumper_v_edge', label: '범퍼 컷 중앙높이 (px)',     min: 460, max: 710, step: 2,   dec: 0 },
    { key: 'bumper_v_arch', label: '범퍼 컷 곡률 (arch px)',    min: -40, max: 80,  step: 1,   dec: 0 },
    { key: 'w_bay',         label: '주차칸 기준폭 W_bay (m)',   min: 2.00,max: 3.20,step: 0.02,dec: 2 },
    { key: 'y_bay',         label: '주차칸 좌우 이동 Y_bay (m)',min: -1.50,max:1.50,step: 0.02,dec: 2 },
  ],
  odom: [
    { key: 'default_steer_ratio',   label: '조향비 (Steer Ratio)',  min: 9.5,  max: 18.5, step: 0.05, dec: 2 },
    { key: 'sas_offset_deg',        label: '핸들 영점 오프셋 (°)', min: -5.0, max: 5.0,  step: 0.1,  dec: 2 },
    { key: 'wheel_diff_weight_pct', label: '후륜 휠차 비중 (%)',    min: 0,    max: 200,  step: 5,    dec: 0 },
    { key: 'camera_latency_ms',     label: '카메라-CAN 지연 (ms)',  min: -500, max: 1000, step: 10,   dec: 0 },
    { key: 'fuse_max_alpha',        label: '퓨징 최대 알파',        min: 0.40, max: 0.99, step: 0.02, dec: 2 },
    { key: 'depth_decay_per_m',     label: '깊이 최신성 감쇠 (/m)', min: 0.01, max: 0.15, step: 0.005,dec: 3 },
  ],
  body: [
    { key: 'wheelbase_m',            label: '축거 Wheelbase (m)',      min: 2.20, max: 3.40, step: 0.005, dec: 3 },
    { key: 'track_m',                label: '전륜 윤거 Track (m)',     min: 1.30, max: 1.90, step: 0.005, dec: 3 },
    { key: 'effective_rear_track_m', label: '유효 후륜 윤거 (m)',      min: 1.30, max: 1.90, step: 0.005, dec: 3 },
    { key: 'rear_overhang_m',        label: '리어 오버행 (m)',         min: 0.45, max: 1.50, step: 0.005, dec: 3 },
    { key: 'front_overhang_m',       label: '프론트 오버행 (m)',       min: 0.45, max: 1.50, step: 0.005, dec: 3 },
    { key: 'width_mirrors_m',        label: '미러 포함 전폭 (m)',      min: 1.60, max: 2.40, step: 0.005, dec: 3 },
  ]
};

const EXTRA_DEFAULTS = {
  w_bay: 2.50,
  y_bay: 0.00,
  sas_offset_deg: 0.0,
  wheel_diff_weight_pct: 45,
  camera_latency_ms: 60,
  fuse_max_alpha: 0.98,
  depth_decay_per_m: 0.065,
};

const state = {
  tab: 'single',
  profiles: {},
  profileId: 'de22ev',
  params: {},
  defaultParams: {},
  pins: [],
  session: null,
  poses: [],
  frameImgs: new Map(),
  frameIdx: 0,
  playing: false,
  playTimer: null,
  camImage: null,
  gl: null,
  validUMin: 24.0,
  validUMax: 1255.0,
  uploadVideo: null,
  manualPair: { mp4: null, tel: null, rep: null },
  rebuildTimer: null,
  helperStep: 2,
  uiMode: 'simple',
  undoStack: [],
  guidedPick: null,
  ab: { open: false, roundIdx: 0, scale: 1.0, baseParams: null, history: [], candidates: [], viewMode: 'rd', viewFrameIdx: 0 },
  nudge: {
    active: false, dx_m: 0.0, dy_m: 0.0, dtheta_deg: 0.0,
    alpha: 0.75, freezeMode: 'prev_gear', lockLateral: true,
    dragging: false, dragStartX: 0, dragStartY: 0, startDx: 0, startDy: 0,
  },
  synthAlgo: 'v2',
  v2Poses: null,
  v2Sig: '',
  v2Stats: null,
  v2Pending: false,
};

// =========================================================================
// Synthetic default calibration checkerboard/stall image so page works on load
// =========================================================================
function buildSyntheticCameraCanvas(p) {
  const c = document.createElement('canvas');
  c.width = 1280; c.height = 720;
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#1E242E';
  ctx.fillRect(0, 0, 1280, 720);
  // Subtle garage floor & horizon gradient
  const g = ctx.createLinearGradient(0, 260, 0, 720);
  g.addColorStop(0, '#2C333E');
  g.addColorStop(1, '#4B5563');
  ctx.fillStyle = g;
  ctx.fillRect(0, 270, 1280, 450);

  // Project a 2.50 m parking stall + yellow stopper + 1m reference ticks via preset
  const proj = (dBeh, yVeh) => projectGround(dBeh, yVeh, p, p.default_pitch_trim || 0, p.default_yaw_trim || 0);
  const drawPolyLine = (pts, col, lw) => {
    ctx.beginPath();
    let started = false;
    for (const [d, y] of pts) {
      const uv = proj(d, y);
      if (!uv) continue;
      if (!started) { ctx.moveTo(uv[0], uv[1]); started = true; }
      else ctx.lineTo(uv[0], uv[1]);
    }
    ctx.strokeStyle = col; ctx.lineWidth = lw; ctx.stroke();
  };
  for (const yRail of [-1.25, 1.25]) {
    const pts = [];
    for (let d = 0.2; d <= 5.5; d += 0.15) pts.push([d, yRail]);
    drawPolyLine(pts, '#E2E8F0', 12);
  }
  const backPts = [];
  for (let y = -1.25; y <= 1.25; y += 0.1) backPts.push([4.2, y]);
  drawPolyLine(backPts, '#E2E8F0', 10);
  const stPts = [];
  for (let y = -0.85; y <= 0.85; y += 0.1) stPts.push([0.95, y]);
  drawPolyLine(stPts, '#EAB308', 22);

  // Simulated bumper lip along bottom curve
  ctx.beginPath();
  ctx.moveTo(0, 720);
  for (let u = 0; u <= 1280; u += 20) {
    const sx = (u - 640) / 640;
    const v = 620 + 22 * (1 - sx * sx);
    ctx.lineTo(u, v);
  }
  ctx.lineTo(1280, 720);
  ctx.closePath();
  ctx.fillStyle = '#CBD5E1';
  ctx.fill();

  ctx.fillStyle = 'rgba(11,14,20,0.78)';
  ctx.fillRect(16, 16, 510, 32);
  ctx.fillStyle = '#8B9BB0';
  ctx.font = '13px sans-serif';
  ctx.fillText('샘플 가상 주차선 (상단에서 실차 사진 또는 USB 세션을 불러오세요)', 26, 37);
  return c;
}

// =========================================================================
// Exact Kannala-Brandt Math (1:1 parity with VavCalibration.java)
// =========================================================================
function projectGround(dBeh, yVeh, p, pitchTrimDeg, yawTrimDeg) {
  const yawT = (yawTrimDeg || 0) * Math.PI / 180;
  const ct = Math.cos(yawT), st = Math.sin(yawT);
  // VavGlRenderer rotates mesh coords -> vehicle coords by +yawTrim; inverse maps vehicle -> mesh by -yawTrim
  const rx = ct * (-dBeh) + st * yVeh;
  const ry = -st * (-dBeh) + ct * yVeh;
  const dx = -rx;
  const dy = -ry;
  const dz = p.cam_z;

  const yaw = p.yaw_deg * Math.PI / 180;
  const pitch = (p.pitch_deg + (pitchTrimDeg || 0)) * Math.PI / 180;
  const roll = p.roll_deg * Math.PI / 180;
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const cr = Math.cos(roll), sr = Math.sin(roll);

  const pf = dx * cy + dy * sy;
  const pr = -dx * sy + dy * cy;
  const pd = dz;
  const zc = pf * cp + pd * sp;
  if (zc <= 0.05) return null;
  const yc = -pf * sp + pd * cp;
  const xc = pr;
  const xc2 = xc * cr - yc * sr;
  const yc2 = xc * sr + yc * cr;

  const invZ = 1.0 / zc;
  const xn = xc2 * invZ, yn = yc2 * invZ;
  const r = Math.hypot(xn, yn);
  const th = Math.atan(r);
  const t2 = th * th;
  const thd = th * (1.0 + p.k1 * t2 + p.k2 * t2 * t2);
  const sc = r > 1e-8 ? thd / r : 1.0;
  return [p.cx + p.fx * sc * xn, p.cy + p.fy * sc * yn];
}

// =========================================================================
// WebGL2 Real-Time Single-Frame BEV + Replay FBO Engine
// =========================================================================
const VS_QUAD = `#version 300 es
in vec2 aPos;
in vec2 aTex;
out vec2 vTex;
void main() {
  gl_Position = vec4(aPos, 0.0, 1.0);
  vTex = aTex;
}`;

const FS_SINGLE_BEV = `#version 300 es
precision highp float;
in vec2 vTex;
out vec4 fragColor;

uniform sampler2D uCamTex;
uniform float uSplitEnable;
uniform float uSplitX;
uniform float uPgsMask;
uniform vec2 uValidU;
uniform float uEnhance;

// Parameter blocks: [0]=fx, [1]=fy, [2]=k1, [3]=k2, [4]=cx, [5]=cy,
// [6]=pitchEffRad, [7]=yawRad, [8]=rollRad, [9]=camZ, [10]=camX,
// [11]=minVPx, [12]=bumperEdge, [13]=bumperArch, [14]=cosYawTrim, [15]=sinYawTrim
uniform float uCur[16];
uniform float uDef[16];

bool isBL(vec3 c) {
  return (c.b > 0.30) && ((c.b - c.r) > 0.13) && ((c.b - c.g) > 0.08);
}
bool isRD(vec3 c) {
  return (c.r > 0.44) && (c.g < 0.46) && (c.b < 0.52) && ((c.r - c.g) > 0.19) && ((c.r - c.b) > 0.18) && ((c.g - c.b) < 0.10);
}
bool isNW(vec3 c) {
  float mx = max(c.r, max(c.g, c.b));
  float mn = min(c.r, min(c.g, c.b));
  return (mn > 0.42) && ((mx - mn) < 0.18);
}
bool isYL(vec3 c) {
  float rg = c.r - c.g;
  float gb = c.g - c.b;
  float rb = c.r - c.b;
  bool warmSat = (rg < 0.16) || ((rg < 0.22) && (gb > 0.26) && (rb > 0.42));
  return (c.r > 0.45) && (c.g > 0.34) && (gb > 0.20) && (rb > 0.26) && ((c.g - c.r) < 0.08) && warmSat;
}

vec4 evalParam(float p[16], float vx, float vy) {
  float camX = p[10];
  float dxv = vx - camX;
  float rx = p[14] * dxv + p[15] * vy;
  float ry = -p[15] * dxv + p[14] * vy;
  float xvM = camX + rx;
  float dBeh = -(xvM - camX);
  if (dBeh < 0.14 || dBeh > 2.60 || abs(ry) > 2.25) {
    return vec4(0.0);
  }
  float dx = -(xvM - camX);
  float dy = -ry;
  float dz = p[9];
  float cy_ = cos(p[7]), sy_ = sin(p[7]);
  float cp_ = cos(p[6]), sp_ = sin(p[6]);
  float cr_ = cos(p[8]), sr_ = sin(p[8]);
  float pf = dx * cy_ + dy * sy_;
  float pr = -dx * sy_ + dy * cy_;
  float zc = pf * cp_ + dz * sp_;
  if (zc <= 0.05) return vec4(0.0);
  float yc = -pf * sp_ + dz * cp_;
  float xc = pr;
  float xc2 = xc * cr_ - yc * sr_;
  float yc2 = xc * sr_ + yc * cr_;
  float invZ = 1.0 / zc;
  float xn = xc2 * invZ;
  float yn = yc2 * invZ;
  float r = sqrt(xn * xn + yn * yn);
  float th = atan(r);
  float t2 = th * th;
  float thd = th * (1.0 + p[2] * t2 + p[3] * t2 * t2);
  float sc = r > 1e-6 ? (thd / r) : 1.0;
  float uPx = p[4] + p[0] * sc * xn;
  float vPx = p[5] + p[1] * sc * yn;

  float sx = (uPx - 640.0) / 640.0;
  float bumperV = p[12] + p[13] * (1.0 - sx * sx);
  float margin = bumperV - vPx;
  if (uPx < uValidU.x || uPx > uValidU.y || vPx < p[11] || margin <= 0.0) {
    return vec4(0.0);
  }

  vec2 uv = vec2(uPx / 1280.0, vPx / 720.0);
  vec3 c0 = texture(uCamTex, uv).rgb;
  if (uPgsMask > 0.5) {
    vec2 dx = vec2(6.0 / 720.0, 0.0);
    vec2 dy = vec2(0.0, 3.2 / 240.0);
    vec2 d1 = dx + dy;
    vec2 d2 = dx - dy;
    vec3 s1 = texture(uCamTex, uv - d1).rgb;
    vec3 s2 = texture(uCamTex, uv + d1).rgb;
    vec3 s3 = texture(uCamTex, uv - d2).rgb;
    vec3 s4 = texture(uCamTex, uv + d2).rgb;
    vec3 s5 = texture(uCamTex, uv - dx).rgb;
    vec3 s6 = texture(uCamTex, uv + dx).rgb;
    vec3 s7 = texture(uCamTex, uv - dy).rgb;
    vec3 s8 = texture(uCamTex, uv + dy).rgb;
    if (isBL(c0) || isBL(s1) || isBL(s2) || isBL(s3) || isBL(s4)
        || isBL(s5) || isBL(s6) || isBL(s7) || isBL(s8)) return vec4(0.0);
    bool c0Rd = isRD(c0);
    bool rNb = isRD(s1) || isRD(s2) || isRD(s3) || isRD(s4)
        || isRD(s5) || isRD(s6) || isRD(s7) || isRD(s8);
    bool rAny = c0Rd || (rNb && !isNW(c0));
    if (rAny) {
      vec2 rw1 = d1 * 2.4, rw2 = d2 * 2.4;
      float rCnt = 0.0;
      if (isRD(texture(uCamTex, uv - rw1).rgb)) rCnt += 1.0;
      if (isRD(texture(uCamTex, uv + rw1).rgb)) rCnt += 1.0;
      if (isRD(texture(uCamTex, uv - rw2).rgb)) rCnt += 1.0;
      if (isRD(texture(uCamTex, uv + rw2).rgb)) rCnt += 1.0;
      if (rCnt < 3.0) return vec4(0.0);
    }
    bool yAny = isYL(c0) || isYL(s1) || isYL(s2) || isYL(s3) || isYL(s4)
        || isYL(s5) || isYL(s6) || isYL(s7) || isYL(s8);
    if (yAny) {
      vec2 w1 = d1 * 2.4, w2 = d2 * 2.4;
      bool ySolid = isYL(c0)
        && isYL(texture(uCamTex, uv - w1).rgb)
        && isYL(texture(uCamTex, uv + w1).rgb)
        && isYL(texture(uCamTex, uv - w2).rgb)
        && isYL(texture(uCamTex, uv + w2).rgb);
      if (!ySolid) return vec4(0.0);
    }
  }
  float nearFade = smoothstep(0.16, 0.32, dBeh);
  float farFade = 1.0 - smoothstep(1.85, 2.55, dBeh);
  float sideFade = 1.0 - smoothstep(1.55, 2.20, abs(ry));
  float bmpFade = clamp(margin / 14.0, 0.0, 1.0);
  float alpha = nearFade * farFade * sideFade * bmpFade;
  if (uEnhance > 0.01) {
    vec2 du = vec2(1.0 / 640.0, 0.0);
    vec2 dv = vec2(0.0, 1.0 / 360.0);
    vec3 n = texture(uCamTex, uv - dv).rgb;
    vec3 s = texture(uCamTex, uv + dv).rgb;
    vec3 w = texture(uCamTex, uv - du).rgb;
    vec3 e = texture(uCamTex, uv + du).rgb;
    vec3 mn = min(c0, min(min(n, s), min(w, e)));
    vec3 mx = max(c0, max(max(n, s), max(w, e)));
    vec3 amp = sqrt(clamp(min(mn, 1.0 - mx) / max(mx, vec3(1e-4)), 0.0, 1.0));
    float peak = -1.0 / mix(8.0, 4.5, uEnhance);
    vec3 wc = amp * peak;
    vec3 cas = clamp((c0 + (n + s + w + e) * wc) / (1.0 + 4.0 * wc), 0.0, 1.0);
    c0 = mix(c0, cas, uEnhance);
  }
  return vec4(c0, alpha);
}

void main() {
  float vx = -3.8 + vTex.y * 9.0;
  float vy = 4.0 - vTex.x * 8.0;
  bool useDef = (uSplitEnable > 0.5 && vTex.x < uSplitX);
  vec4 samp = useDef ? evalParam(uDef, vx, vy) : evalParam(uCur, vx, vy);
  vec3 slate = vec3(0.078, 0.098, 0.133);
  vec3 rgb = mix(slate, samp.rgb, samp.a);
  if (uSplitEnable > 0.5 && abs(vTex.x - uSplitX) < 0.0025) {
    rgb = vec3(0.137, 0.894, 0.773);
  }
  fragColor = vec4(rgb, 1.0);
}`;

// Replay Tab FBO Fusion & Display Shaders (mirrors VavGlRenderer.java)
const VS_REPLAY_FUSE = `#version 300 es
in vec2 aVehPos;
in vec2 aCamUv;
in vec3 aMeta;
uniform vec4 uPoseBase;
uniform float uCamX;
uniform vec2 uCamYawCS;
uniform float uWorldSize;
uniform vec2 uTileOffset;
uniform float uDepthBias;
uniform float uZLockMode;
out vec2 vCamUv;
out vec2 vMeta;
void main() {
  float rx = aVehPos.x - uCamX;
  float ry = aVehPos.y;
  float vx = uCamX + uCamYawCS.x * rx - uCamYawCS.y * ry;
  float vy = uCamYawCS.y * rx + uCamYawCS.x * ry;
  float wx = uPoseBase.x + uPoseBase.z * vx - uPoseBase.w * vy;
  float wy = uPoseBase.y + uPoseBase.w * vx + uPoseBase.z * vy;
  vec2 uv = (vec2(wx, wy) / uWorldSize) - uTileOffset;
  float zWin = (uZLockMode > 0.5)
    ? clamp(aMeta.z + uDepthBias, 0.02, 0.98)
    : clamp(uDepthBias + 0.48 * aMeta.z, 0.01, 0.99);
  gl_Position = vec4(2.0 * uv - 1.0, 2.0 * zWin - 1.0, 1.0);
  vCamUv = vec2(aCamUv.x, 1.0 - aCamUv.y);
  vMeta = aMeta.xy;
}`;

const FS_REPLAY_FUSE = `#version 300 es
precision highp float;
in vec2 vCamUv;
in vec2 vMeta;
out vec4 fragColor;
uniform sampler2D sCam;
uniform float uPgsMask;
uniform float uPremulOut;
uniform float uZLockMode;
bool isBL(vec3 c) {
  return (c.b > 0.30) && ((c.b - c.r) > 0.13) && ((c.b - c.g) > 0.08);
}
bool isRD(vec3 c) {
  return (c.r > 0.44) && (c.g < 0.46) && (c.b < 0.52) && ((c.r - c.g) > 0.19) && ((c.r - c.b) > 0.18) && ((c.g - c.b) < 0.10);
}
bool isNW(vec3 c) {
  float mx = max(c.r, max(c.g, c.b));
  float mn = min(c.r, min(c.g, c.b));
  return (mn > 0.42) && ((mx - mn) < 0.18);
}
bool isYL(vec3 c) {
  float rg = c.r - c.g;
  float gb = c.g - c.b;
  float rb = c.r - c.b;
  bool warmSat = (rg < 0.16) || ((rg < 0.22) && (gb > 0.26) && (rb > 0.42));
  return (c.r > 0.45) && (c.g > 0.34) && (gb > 0.20) && (rb > 0.26) && ((c.g - c.r) < 0.08) && warmSat;
}
void main() {
  if (vMeta.x < 0.02 || vMeta.y <= 0.0) discard;
  vec4 c0 = texture(sCam, vCamUv);
  bool pgsHit = false;
  if (uPgsMask > 0.5) {
    vec2 dx = vec2(5.6 / 720.0, 0.0);
    vec2 dy = vec2(0.0, 3.0 / 240.0);
    vec2 d1 = dx + dy;
    vec2 d2 = dx - dy;
    vec3 s1 = texture(sCam, vCamUv - d1).rgb;
    vec3 s2 = texture(sCam, vCamUv + d1).rgb;
    vec3 s3 = texture(sCam, vCamUv - d2).rgb;
    vec3 s4 = texture(sCam, vCamUv + d2).rgb;
    vec3 s5 = texture(sCam, vCamUv - dx).rgb;
    vec3 s6 = texture(sCam, vCamUv + dx).rgb;
    vec3 s7 = texture(sCam, vCamUv - dy).rgb;
    vec3 s8 = texture(sCam, vCamUv + dy).rgb;
    pgsHit = isBL(c0.rgb) || isBL(s1) || isBL(s2) || isBL(s3) || isBL(s4)
        || isBL(s5) || isBL(s6) || isBL(s7) || isBL(s8);
    bool rSolid = false;
    if (!pgsHit) {
      bool c0Rd = isRD(c0.rgb);
      bool rNb = isRD(s1) || isRD(s2) || isRD(s3) || isRD(s4)
          || isRD(s5) || isRD(s6) || isRD(s7) || isRD(s8);
      bool rAny = c0Rd || (rNb && !isNW(c0.rgb));
      if (rAny) {
        vec2 rw1 = d1 * 2.4, rw2 = d2 * 2.4;
        float rCnt = 0.0;
        if (isRD(texture(sCam, vCamUv - rw1).rgb)) rCnt += 1.0;
        if (isRD(texture(sCam, vCamUv + rw1).rgb)) rCnt += 1.0;
        if (isRD(texture(sCam, vCamUv - rw2).rgb)) rCnt += 1.0;
        if (isRD(texture(sCam, vCamUv + rw2).rgb)) rCnt += 1.0;
        rSolid = (rCnt >= 3.0);
        if (!rSolid) pgsHit = true;
      }
    }
    if (!pgsHit) {
      bool yAny = isYL(c0.rgb) || isYL(s1) || isYL(s2) || isYL(s3) || isYL(s4)
          || isYL(s5) || isYL(s6) || isYL(s7) || isYL(s8);
      if (yAny) {
        vec2 w1 = d1 * 2.4, w2 = d2 * 2.4;
        bool ySolid = isYL(c0.rgb)
            && isYL(texture(sCam, vCamUv - w1).rgb)
            && isYL(texture(sCam, vCamUv + w1).rgb)
            && isYL(texture(sCam, vCamUv - w2).rgb)
            && isYL(texture(sCam, vCamUv + w2).rgb);
        if (!ySolid) pgsHit = true;
      }
    }
    if (!pgsHit && max(c0.r, max(c0.g, c0.b)) < 0.36) {
      vec2 oX = dx * 1.55;
      vec2 oY = dy * 1.55;
      vec2 od1 = (oX + oY) * 0.72;
      vec2 od2 = (oX - oY) * 0.72;
      vec3 n1 = texture(sCam, vCamUv - oX).rgb;
      vec3 n2 = texture(sCam, vCamUv + oX).rgb;
      vec3 n3 = texture(sCam, vCamUv - oY).rgb;
      vec3 n4 = texture(sCam, vCamUv + oY).rgb;
      vec3 n5 = texture(sCam, vCamUv - od1).rgb;
      vec3 n6 = texture(sCam, vCamUv + od1).rgb;
      vec3 n7 = texture(sCam, vCamUv - od2).rgb;
      vec3 n8 = texture(sCam, vCamUv + od2).rgb;
      if (isBL(n1) || isBL(n2) || isBL(n3) || isBL(n4)
          || isBL(n5) || isBL(n6) || isBL(n7) || isBL(n8)
          || isYL(n1) || isYL(n2) || isYL(n3) || isYL(n4)
          || isYL(n5) || isYL(n6) || isYL(n7) || isYL(n8)) pgsHit = true;
      if (!pgsHit && !rSolid && (isRD(n1) || isRD(n2) || isRD(n3) || isRD(n4)
          || isRD(n5) || isRD(n6) || isRD(n7) || isRD(n8))) {
        vec2 rd1 = d1 * 2.4, rd2 = d2 * 2.4;
        float rnCnt = 0.0;
        if (isRD(texture(sCam, vCamUv - rd1).rgb)) rnCnt += 1.0;
        if (isRD(texture(sCam, vCamUv + rd1).rgb)) rnCnt += 1.0;
        if (isRD(texture(sCam, vCamUv - rd2).rgb)) rnCnt += 1.0;
        if (isRD(texture(sCam, vCamUv + rd2).rgb)) rnCnt += 1.0;
        if (rnCnt < 3.0) pgsHit = true;
      }
    }
    if (pgsHit) {
      vec2 ix1 = vec2(15.0 / 720.0, 0.0);
      vec2 iy1 = vec2(0.0, 8.5 / 240.0);
      vec2 ix2 = vec2(23.0 / 720.0, 0.0);
      vec2 iy2 = vec2(0.0, 13.0 / 240.0);
      vec3 t[8];
      t[0] = texture(sCam, vCamUv - ix1).rgb;
      t[1] = texture(sCam, vCamUv + ix1).rgb;
      t[2] = texture(sCam, vCamUv - iy1).rgb;
      t[3] = texture(sCam, vCamUv + iy1).rgb;
      t[4] = texture(sCam, vCamUv - ix2).rgb;
      t[5] = texture(sCam, vCamUv + ix2).rgb;
      t[6] = texture(sCam, vCamUv - iy2).rgb;
      t[7] = texture(sCam, vCamUv + iy2).rgb;
      vec3 accB = vec3(0.0), accA = vec3(0.0);
      float cntB = 0.0, cntA = 0.0;
      for (int k = 0; k < 8; k++) {
        if (!isBL(t[k]) && !isRD(t[k]) && !isYL(t[k])) {
          accA += t[k]; cntA += 1.0;
          if (max(t[k].r, max(t[k].g, t[k].b)) >= 0.24) {
            accB += t[k]; cntB += 1.0;
          }
        }
      }
      if (cntB >= 0.5) c0.rgb = accB / cntB;
      else if (cntA >= 0.5) c0.rgb = accA / cntA;
      else discard;
    }
  }
  bool isGlare = (c0.r > 0.92 && c0.g > 0.92 && c0.b > 0.92);
  float glareW = isGlare ? 0.25 : 1.0;
  float alpha = vMeta.x * glareW * (pgsHit ? 0.28 : 1.0);
  if (alpha < 0.02) discard;
  float fragZ = gl_FragCoord.z;
  if (uZLockMode > 0.5) {
    if (pgsHit) {
      fragZ = 0.985;
    } else {
      if (isGlare) fragZ = min(0.96, fragZ + 0.35);
      if (vMeta.x < 0.20) fragZ = max(fragZ, 0.95);
    }
  }
  gl_FragDepth = fragZ;
  fragColor = (uPremulOut > 0.5) ? vec4(c0.rgb * alpha, alpha) : vec4(c0.rgb, alpha);
}`;

const VS_REPLAY_BG = `#version 300 es
in vec2 aPos;
in vec2 aTex;
uniform vec4 uPoseBase;
uniform float uWorldSize;
out vec2 vWorldUv;
void main() {
  gl_Position = vec4(aPos, 0.0, 1.0);
  float xv = -3.8 + aTex.y * 9.0;
  float yv = 4.0 - aTex.x * 8.0;
  float wx = uPoseBase.x + uPoseBase.z * xv - uPoseBase.w * yv;
  float wy = uPoseBase.y + uPoseBase.w * xv + uPoseBase.z * yv;
  vWorldUv = vec2(wx, wy) / uWorldSize;
}`;

const FS_REPLAY_BG = `#version 300 es
precision highp float;
in vec2 vWorldUv;
out vec4 fragColor;
uniform sampler2D sWorld;
uniform float uEnhance;
uniform float uFboSize;

vec4 sampleWorldCatmullRom(vec2 uv) {
  vec2 texSize = vec2(uFboSize);
  vec2 samplePos = uv * texSize;
  vec2 texPos1 = floor(samplePos - 0.5) + 0.5;
  vec2 f = samplePos - texPos1;
  vec2 w0 = f * (-0.5 + f * (1.0 - 0.5 * f));
  vec2 w1 = 1.0 + f * f * (-2.5 + 1.5 * f);
  vec2 w2 = f * (0.5 + f * (2.0 - 1.5 * f));
  vec2 w3 = f * f * (-0.5 + 0.5 * f);
  vec2 w12 = w1 + w2;
  vec2 offset12 = w2 / max(w12, vec2(1e-5));
  vec2 tc0 = (texPos1 - 1.0) / texSize;
  vec2 tc3 = (texPos1 + 2.0) / texSize;
  vec2 tc12 = (texPos1 + offset12) / texSize;
  vec4 res =
      texture(sWorld, vec2(tc12.x, tc0.y))  * (w12.x * w0.y) +
      texture(sWorld, vec2(tc0.x,  tc12.y)) * (w0.x  * w12.y) +
      texture(sWorld, vec2(tc12.x, tc12.y)) * (w12.x * w12.y) +
      texture(sWorld, vec2(tc3.x,  tc12.y)) * (w3.x  * w12.y) +
      texture(sWorld, vec2(tc12.x, tc3.y))  * (w12.x * w3.y);
  float wSum = w12.x * w0.y + w0.x * w12.y + w12.x * w12.y + w3.x * w12.y + w12.x * w3.y;
  return max(vec4(0.0), res / max(wSum, 1e-4));
}

vec4 unpremulWorld(vec2 uv) {
  vec4 s = texture(sWorld, uv);
  return vec4(clamp(s.rgb / max(s.a, 0.035), 0.0, 1.0), s.a);
}

void main() {
  vec4 wLin = texture(sWorld, vWorldUv);
  vec4 wSample = (uEnhance > 0.01 && wLin.a > 0.25)
    ? mix(wLin, sampleWorldCatmullRom(vWorldUv), uEnhance)
    : wLin;
  vec3 slate = vec3(0.078, 0.098, 0.133);
  vec3 floorCol = clamp(wSample.rgb / max(wSample.a, 0.035), 0.0, 1.0);
  float vis = smoothstep(0.03, 0.16, wSample.a);
  if (wSample.a < 0.22) {
    float r1 = 10.0 / 1024.0;
    vec4 sL = texture(sWorld, vWorldUv - vec2(r1, 0.0));
    vec4 sR = texture(sWorld, vWorldUv + vec2(r1, 0.0));
    vec4 sU = texture(sWorld, vWorldUv - vec2(0.0, r1));
    vec4 sD = texture(sWorld, vWorldUv + vec2(0.0, r1));
    float nearA = max(max(sL.a, sR.a), max(sU.a, sD.a));
    if (nearA >= 0.15) {
      vec3 fillC = vec3(0.0);
      float fillW = 0.0;
      if (sL.a > 0.20 && sR.a > 0.20) {
        float wt = min(sL.a, sR.a);
        fillC += 0.5 * (clamp(sL.rgb / sL.a, 0.0, 1.0) + clamp(sR.rgb / sR.a, 0.0, 1.0)) * wt;
        fillW += wt;
      }
      if (sU.a > 0.20 && sD.a > 0.20) {
        float wt = min(sU.a, sD.a);
        fillC += 0.5 * (clamp(sU.rgb / sU.a, 0.0, 1.0) + clamp(sD.rgb / sD.a, 0.0, 1.0)) * wt;
        fillW += wt;
      }
      float d1 = 7.5 / 1024.0;
      vec4 sA1 = texture(sWorld, vWorldUv - vec2(d1, d1));
      vec4 sB1 = texture(sWorld, vWorldUv + vec2(d1, d1));
      if (sA1.a > 0.20 && sB1.a > 0.20) {
        float wt = min(sA1.a, sB1.a);
        fillC += 0.5 * (clamp(sA1.rgb / sA1.a, 0.0, 1.0) + clamp(sB1.rgb / sB1.a, 0.0, 1.0)) * wt;
        fillW += wt;
      }
      vec4 sA2 = texture(sWorld, vWorldUv - vec2(d1, -d1));
      vec4 sB2 = texture(sWorld, vWorldUv + vec2(d1, -d1));
      if (sA2.a > 0.20 && sB2.a > 0.20) {
        float wt = min(sA2.a, sB2.a);
        fillC += 0.5 * (clamp(sA2.rgb / sA2.a, 0.0, 1.0) + clamp(sB2.rgb / sB2.a, 0.0, 1.0)) * wt;
        fillW += wt;
      }
      if (fillW < 0.01) {
        float r2 = 18.0 / 1024.0;
        vec4 sL2 = texture(sWorld, vWorldUv - vec2(r2, 0.0));
        vec4 sR2 = texture(sWorld, vWorldUv + vec2(r2, 0.0));
        if (sL2.a > 0.20 && sR2.a > 0.20) {
          float wt = min(sL2.a, sR2.a);
          fillC += 0.5 * (clamp(sL2.rgb / sL2.a, 0.0, 1.0) + clamp(sR2.rgb / sR2.a, 0.0, 1.0)) * wt;
          fillW += wt;
        }
        vec4 sU2 = texture(sWorld, vWorldUv - vec2(0.0, r2));
        vec4 sD2 = texture(sWorld, vWorldUv + vec2(0.0, r2));
        if (sU2.a > 0.20 && sD2.a > 0.20) {
          float wt = min(sU2.a, sD2.a);
          fillC += 0.5 * (clamp(sU2.rgb / sU2.a, 0.0, 1.0) + clamp(sD2.rgb / sD2.a, 0.0, 1.0)) * wt;
          fillW += wt;
        }
        float d2 = 13.5 / 1024.0;
        vec4 sP1 = texture(sWorld, vWorldUv - vec2(d2, d2));
        vec4 sQ1 = texture(sWorld, vWorldUv + vec2(d2, d2));
        if (sP1.a > 0.20 && sQ1.a > 0.20) {
          float wt = min(sP1.a, sQ1.a);
          fillC += 0.5 * (clamp(sP1.rgb / sP1.a, 0.0, 1.0) + clamp(sQ1.rgb / sQ1.a, 0.0, 1.0)) * wt;
          fillW += wt;
        }
        vec4 sP2 = texture(sWorld, vWorldUv - vec2(d2, -d2));
        vec4 sQ2 = texture(sWorld, vWorldUv + vec2(d2, -d2));
        if (sP2.a > 0.20 && sQ2.a > 0.20) {
          float wt = min(sP2.a, sQ2.a);
          fillC += 0.5 * (clamp(sP2.rgb / sP2.a, 0.0, 1.0) + clamp(sQ2.rgb / sQ2.a, 0.0, 1.0)) * wt;
          fillW += wt;
        }
      }
      if (fillW >= 0.01) {
        vec3 bridged = fillC / fillW;
        float origMix = smoothstep(0.03, 0.22, wSample.a);
        floorCol = mix(bridged, floorCol, origMix);
        vis = max(vis, smoothstep(0.18, 0.45, fillW));
      }
    }
  }
  if (uEnhance > 0.01 && vis > 0.45 && wSample.a >= 0.22) {
    float stepUv = 1.35 / max(uFboSize, 512.0);
    vec4 n = unpremulWorld(vWorldUv + vec2(0.0, -stepUv));
    vec4 s = unpremulWorld(vWorldUv + vec2(0.0,  stepUv));
    vec4 w = unpremulWorld(vWorldUv + vec2(-stepUv, 0.0));
    vec4 e = unpremulWorld(vWorldUv + vec2( stepUv, 0.0));
    float minA = min(min(n.a, s.a), min(w.a, e.a));
    if (minA > 0.22) {
      vec3 lumW = vec3(0.299, 0.587, 0.114);
      float lc = dot(floorCol, lumW);
      float wn = 1.0 - smoothstep(0.015, 0.045, abs(dot(n.rgb, lumW) - lc));
      float ws = 1.0 - smoothstep(0.015, 0.045, abs(dot(s.rgb, lumW) - lc));
      float ww = 1.0 - smoothstep(0.015, 0.045, abs(dot(w.rgb, lumW) - lc));
      float we = 1.0 - smoothstep(0.015, 0.045, abs(dot(e.rgb, lumW) - lc));
      vec3 dsum = n.rgb * wn + s.rgb * ws + w.rgb * ww + e.rgb * we;
      float dw = wn + ws + ww + we;
      vec3 baseC = (dw > 0.1) ? mix(floorCol, dsum / dw, 0.30 * uEnhance) : floorCol;
      vec3 mn = min(baseC, min(min(n.rgb, s.rgb), min(w.rgb, e.rgb)));
      vec3 mx = max(baseC, max(max(n.rgb, s.rgb), max(w.rgb, e.rgb)));
      float contrast = dot(mx - mn, lumW);
      float edgeMask = smoothstep(0.035, 0.10, contrast);
      vec3 amp = sqrt(clamp(min(mn, 1.0 - mx) / max(mx, vec3(1e-4)), 0.0, 1.0));
      float peak = -1.0 / mix(9.0, 5.2, uEnhance);
      vec3 wc = amp * peak * edgeMask;
      vec3 cas = clamp((baseC + (n.rgb + s.rgb + w.rgb + e.rgb) * wc) / (1.0 + 4.0 * wc), 0.0, 1.0);
      floorCol = mix(floorCol, cas, uEnhance * smoothstep(0.45, 0.95, vis));
    }
  }
  fragColor = vec4(mix(slate, floorCol, vis), 1.0);
}`;

const VS_REPLAY_WEDGE = `#version 300 es
in vec2 aPos;
in vec2 aCamUv;
in float aAlpha;
uniform float uCamX;
uniform vec2 uCamYawCS;
uniform vec2 uNudgeXY;
uniform vec2 uNudgeRotCS;
out vec2 vCamUv;
out float vAlpha;
void main() {
  float xv = -3.8 + 0.5 * (aPos.y + 1.0) * 9.0;
  float yv = -aPos.x * 4.0;
  float rx = xv - uCamX;
  float vx = uCamX + uCamYawCS.x * rx - uCamYawCS.y * yv;
  float vy = uCamYawCS.y * rx + uCamYawCS.x * yv;
  float nx = vx - uCamX;
  float ny = vy;
  float vx2 = uCamX + uNudgeRotCS.x * nx - uNudgeRotCS.y * ny + uNudgeXY.x;
  float vy2 = uNudgeRotCS.y * nx + uNudgeRotCS.x * ny + uNudgeXY.y;
  float outX = -vy2 / 4.0;
  float outY = 2.0 * ((vx2 + 3.8) / 9.0) - 1.0;
  gl_Position = vec4(outX, outY, 0.0, 1.0);
  vCamUv = vec2(aCamUv.x, 1.0 - aCamUv.y);
  vAlpha = aAlpha;
}`;

const FS_REPLAY_WEDGE = `#version 300 es
precision highp float;
in vec2 vCamUv;
in float vAlpha;
out vec4 fragColor;
uniform sampler2D sCam;
uniform float uPgsMask;
uniform float uInpaint;
uniform float uAlphaScale;
uniform float uEnhance;
bool isBL(vec3 c) {
  return (c.b > 0.30) && ((c.b - c.r) > 0.13) && ((c.b - c.g) > 0.08);
}
bool isRD(vec3 c) {
  return (c.r > 0.44) && (c.g < 0.46) && (c.b < 0.52) && ((c.r - c.g) > 0.19) && ((c.r - c.b) > 0.18) && ((c.g - c.b) < 0.10);
}
bool isNW(vec3 c) {
  float mx = max(c.r, max(c.g, c.b));
  float mn = min(c.r, min(c.g, c.b));
  return (mn > 0.42) && ((mx - mn) < 0.18);
}
bool isYL(vec3 c) {
  float rg = c.r - c.g;
  float gb = c.g - c.b;
  float rb = c.r - c.b;
  bool warmSat = (rg < 0.16) || ((rg < 0.22) && (gb > 0.26) && (rb > 0.42));
  return (c.r > 0.45) && (c.g > 0.34) && (gb > 0.20) && (rb > 0.26) && ((c.g - c.r) < 0.08) && warmSat;
}
void main() {
  if (vAlpha < 0.01) discard;
  vec4 liveC = texture(sCam, vCamUv);
  bool isPgs = false;
  if (uPgsMask > 0.5) {
    vec2 dx = vec2(6.0 / 720.0, 0.0);
    vec2 dy = vec2(0.0, 3.2 / 240.0);
    vec2 d1 = dx + dy;
    vec2 d2 = dx - dy;
    vec3 s1 = texture(sCam, vCamUv - d1).rgb;
    vec3 s2 = texture(sCam, vCamUv + d1).rgb;
    vec3 s3 = texture(sCam, vCamUv - d2).rgb;
    vec3 s4 = texture(sCam, vCamUv + d2).rgb;
    vec3 s5 = texture(sCam, vCamUv - dx).rgb;
    vec3 s6 = texture(sCam, vCamUv + dx).rgb;
    vec3 s7 = texture(sCam, vCamUv - dy).rgb;
    vec3 s8 = texture(sCam, vCamUv + dy).rgb;
    isPgs = isBL(liveC.rgb) || isBL(s1) || isBL(s2) || isBL(s3) || isBL(s4)
        || isBL(s5) || isBL(s6) || isBL(s7) || isBL(s8);
    if (!isPgs) {
      bool c0Rd = isRD(liveC.rgb);
      bool rNb = isRD(s1) || isRD(s2) || isRD(s3) || isRD(s4)
          || isRD(s5) || isRD(s6) || isRD(s7) || isRD(s8);
      bool rAny = c0Rd || (rNb && !isNW(liveC.rgb));
      if (rAny) {
        vec2 rw1 = d1 * 2.4, rw2 = d2 * 2.4;
        float rCnt = 0.0;
        if (isRD(texture(sCam, vCamUv - rw1).rgb)) rCnt += 1.0;
        if (isRD(texture(sCam, vCamUv + rw1).rgb)) rCnt += 1.0;
        if (isRD(texture(sCam, vCamUv - rw2).rgb)) rCnt += 1.0;
        if (isRD(texture(sCam, vCamUv + rw2).rgb)) rCnt += 1.0;
        if (rCnt < 3.0) isPgs = true;
      }
    }
    if (!isPgs) {
      bool yAny = isYL(liveC.rgb) || isYL(s1) || isYL(s2) || isYL(s3) || isYL(s4)
          || isYL(s5) || isYL(s6) || isYL(s7) || isYL(s8);
      if (yAny) {
        vec2 w1 = d1 * 2.4, w2 = d2 * 2.4;
        bool ySolid = isYL(liveC.rgb)
            && isYL(texture(sCam, vCamUv - w1).rgb)
            && isYL(texture(sCam, vCamUv + w1).rgb)
            && isYL(texture(sCam, vCamUv - w2).rgb)
            && isYL(texture(sCam, vCamUv + w2).rgb);
        if (!ySolid) isPgs = true;
      }
    }
    if (isPgs) {
      if (uInpaint < 0.5) discard;
      vec3 accB = vec3(0.0); vec3 accA = vec3(0.0);
      float cntB = 0.0; float cntA = 0.0;
      vec2 o1 = dx * 2.5;
      vec2 o2 = dy * 2.5;
      vec3 n1 = texture(sCam, vCamUv - o1).rgb;
      vec3 n2 = texture(sCam, vCamUv + o1).rgb;
      vec3 n3 = texture(sCam, vCamUv - o2).rgb;
      vec3 n4 = texture(sCam, vCamUv + o2).rgb;
      if (!isBL(n1) && !isRD(n1) && !isYL(n1)) { accA += n1; cntA += 1.0; if (max(n1.r, max(n1.g, n1.b)) >= 0.24) { accB += n1; cntB += 1.0; } }
      if (!isBL(n2) && !isRD(n2) && !isYL(n2)) { accA += n2; cntA += 1.0; if (max(n2.r, max(n2.g, n2.b)) >= 0.24) { accB += n2; cntB += 1.0; } }
      if (!isBL(n3) && !isRD(n3) && !isYL(n3)) { accA += n3; cntA += 1.0; if (max(n3.r, max(n3.g, n3.b)) >= 0.24) { accB += n3; cntB += 1.0; } }
      if (!isBL(n4) && !isRD(n4) && !isYL(n4)) { accA += n4; cntA += 1.0; if (max(n4.r, max(n4.g, n4.b)) >= 0.24) { accB += n4; cntB += 1.0; } }
      if (cntB >= 0.5) liveC.rgb = accB / cntB;
      else if (cntA >= 0.5) liveC.rgb = accA / cntA;
      else discard;
    }
  }
  if (uEnhance > 0.01 && !isPgs) {
    vec2 du = vec2(1.0 / 640.0, 0.0);
    vec2 dv = vec2(0.0, 1.0 / 360.0);
    vec3 n = texture(sCam, vCamUv - dv).rgb;
    vec3 s = texture(sCam, vCamUv + dv).rgb;
    vec3 w = texture(sCam, vCamUv - du).rgb;
    vec3 e = texture(sCam, vCamUv + du).rgb;
    vec3 c0 = liveC.rgb;
    vec3 mn = min(c0, min(min(n, s), min(w, e)));
    vec3 mx = max(c0, max(max(n, s), max(w, e)));
    vec3 amp = sqrt(clamp(min(mn, 1.0 - mx) / max(mx, vec3(1e-4)), 0.0, 1.0));
    float peak = -1.0 / mix(8.0, 4.5, uEnhance);
    vec3 wc = amp * peak;
    vec3 cas = clamp((c0 + (n + s + w + e) * wc) / (1.0 + 4.0 * wc), 0.0, 1.0);
    liveC.rgb = mix(c0, cas, uEnhance);
  }
  fragColor = vec4(liveC.rgb, vAlpha * uAlphaScale);
}`;

function compileShader(gl, type, src) {
  const s = gl.createShader(type);
  gl.shaderSource(s, src);
  gl.compileShader(s);
  if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
    throw new Error('Shader compile: ' + gl.getShaderInfoLog(s));
  }
  return s;
}
function linkProgram(gl, vsSrc, fsSrc) {
  const p = gl.createProgram();
  gl.attachShader(p, compileShader(gl, gl.VERTEX_SHADER, vsSrc));
  gl.attachShader(p, compileShader(gl, gl.FRAGMENT_SHADER, fsSrc));
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) {
    throw new Error('Program link: ' + gl.getProgramInfoLog(p));
  }
  return p;
}

const WORLD_SIZE_M = 14.08;
const FBO_SIZE = 2048;
const CELL_PX = 32;
const CELL_M = WORLD_SIZE_M / (FBO_SIZE / CELL_PX);
const ACTIVE_HALF_M = 6.6;

function initGl() {
  const canvas = document.getElementById('bevGlCanvas');
  const gl = canvas.getContext('webgl2', { preserveDrawingBuffer: true });
  if (!gl) {
    setStatus('WebGL2 미지원 브라우저입니다', true);
    return;
  }
  const progSingle = linkProgram(gl, VS_QUAD, FS_SINGLE_BEV);
  const progFuse   = linkProgram(gl, VS_REPLAY_FUSE, FS_REPLAY_FUSE);
  const progBg     = linkProgram(gl, VS_REPLAY_BG, FS_REPLAY_BG);
  const progWedge  = linkProgram(gl, VS_REPLAY_WEDGE, FS_REPLAY_WEDGE);

  const quadData = new Float32Array([
    -1, -1,  0, 0,
     1, -1,  1, 0,
    -1,  1,  0, 1,
     1,  1,  1, 1,
  ]);
  const quadBuf = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, quadBuf);
  gl.bufferData(gl.ARRAY_BUFFER, quadData, gl.STATIC_DRAW);

  const fuseVbo = gl.createBuffer();
  const fuseIbo = gl.createBuffer();
  const wedgeVbo = gl.createBuffer();
  const wedgeIbo = gl.createBuffer();

  const makeQuadVao = (prog) => {
    const vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, quadBuf);
    const aPos = gl.getAttribLocation(prog, 'aPos');
    const aTex = gl.getAttribLocation(prog, 'aTex');
    if (aPos >= 0) {
      gl.enableVertexAttribArray(aPos);
      gl.vertexAttribPointer(aPos, 2, gl.FLOAT, false, 16, 0);
    }
    if (aTex >= 0) {
      gl.enableVertexAttribArray(aTex);
      gl.vertexAttribPointer(aTex, 2, gl.FLOAT, false, 16, 8);
    }
    gl.bindVertexArray(null);
    return vao;
  };
  const quadVaoSingle = makeQuadVao(progSingle);
  const quadVaoBg = makeQuadVao(progBg);

  const fuseVao = gl.createVertexArray();
  gl.bindVertexArray(fuseVao);
  gl.bindBuffer(gl.ARRAY_BUFFER, fuseVbo);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, fuseIbo);
  const aVeh = gl.getAttribLocation(progFuse, 'aVehPos');
  const aUv  = gl.getAttribLocation(progFuse, 'aCamUv');
  const aMet = gl.getAttribLocation(progFuse, 'aMeta');
  if (aVeh >= 0) { gl.enableVertexAttribArray(aVeh); gl.vertexAttribPointer(aVeh, 2, gl.FLOAT, false, 28, 0); }
  if (aUv  >= 0) { gl.enableVertexAttribArray(aUv);  gl.vertexAttribPointer(aUv,  2, gl.FLOAT, false, 28, 8); }
  if (aMet >= 0) { gl.enableVertexAttribArray(aMet); gl.vertexAttribPointer(aMet, 3, gl.FLOAT, false, 28, 16); }
  gl.bindVertexArray(null);

  const wedgeVao = gl.createVertexArray();
  gl.bindVertexArray(wedgeVao);
  gl.bindBuffer(gl.ARRAY_BUFFER, wedgeVbo);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, wedgeIbo);
  const wP = gl.getAttribLocation(progWedge, 'aPos');
  const wU = gl.getAttribLocation(progWedge, 'aCamUv');
  const wA = gl.getAttribLocation(progWedge, 'aAlpha');
  if (wP >= 0) { gl.enableVertexAttribArray(wP); gl.vertexAttribPointer(wP, 2, gl.FLOAT, false, 20, 0); }
  if (wU >= 0) { gl.enableVertexAttribArray(wU); gl.vertexAttribPointer(wU, 2, gl.FLOAT, false, 20, 8); }
  if (wA >= 0) { gl.enableVertexAttribArray(wA); gl.vertexAttribPointer(wA, 1, gl.FLOAT, false, 20, 16); }
  gl.bindVertexArray(null);

  const camTex = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, camTex);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);

  // World 2048x2048 RGBA8 FBO + DEPTH_COMPONENT16
  const worldFbo = gl.createFramebuffer();
  const worldTex = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, worldTex);
  gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, FBO_SIZE, FBO_SIZE, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.REPEAT);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.REPEAT);

  const worldDepth = gl.createRenderbuffer();
  gl.bindRenderbuffer(gl.RENDERBUFFER, worldDepth);
  gl.renderbufferStorage(gl.RENDERBUFFER, gl.DEPTH_COMPONENT16, FBO_SIZE, FBO_SIZE);

  gl.bindFramebuffer(gl.FRAMEBUFFER, worldFbo);
  gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, worldTex, 0);
  gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.RENDERBUFFER, worldDepth);
  gl.bindFramebuffer(gl.FRAMEBUFFER, null);

  state.gl = {
    gl, progSingle, progFuse, progBg, progWedge,
    quadBuf, quadVaoSingle, quadVaoBg, fuseVao, wedgeVao,
    camTex, worldFbo, worldTex, worldDepth,
    fuseVbo, fuseIbo, fuseIdxCount: 0, fuseCorners: [],
    wedgeVbo, wedgeIbo, wedgeIdxCount: 0,
    meshSig: '', lastMinCx: -999999, lastMaxCx: 0, lastMinCy: 0, lastMaxCy: 0,
    depthRefDist: 0, lastRevCount: 0, pendingDepthClear: false, postRevSkip: 0,
    hasFused: false, lastFusePose: null, fusedKeyframes: 0, glErrorReported: false,
  };
}

function uploadCamTexture(imgOrCanvas) {
  const g = state.gl;
  if (!g) return;
  const gl = g.gl;
  gl.bindTexture(gl.TEXTURE_2D, g.camTex);
  gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, false);
  gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, imgOrCanvas);
}

function packParamArray(p) {
  const yawT = (p.yaw_trim || 0) * Math.PI / 180;
  return new Float32Array([
    p.fx, p.fy, p.k1, p.k2, p.cx, p.cy,
    (p.pitch_deg + (p.pitch_trim || 0)) * Math.PI / 180,
    p.yaw_deg * Math.PI / 180,
    p.roll_deg * Math.PI / 180,
    p.cam_z, p.cam_x, p.min_v_px, p.bumper_v_edge, p.bumper_v_arch,
    Math.cos(yawT), Math.sin(yawT),
  ]);
}

function drawQuadWithProg(gl, vao) {
  gl.bindVertexArray(vao);
  gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
  gl.bindVertexArray(null);
}

// =========================================================================
// Replay VavMesh Builder (1:1 parity with VavMesh.java)
// =========================================================================
function smoothstep(e0, e1, x) {
  const t = Math.max(0, Math.min(1, (x - e0) / (e1 - e0)));
  return t * t * (3 - 2 * t);
}
function ensureReplayMesh() {
  const g = state.gl;
  const p = state.params;
  const uMin = Math.max(24, state.validUMin || 24);
  const uMax = Math.min(1255, state.validUMax || 1255);
  const sig = [
    p.fx, p.fy, p.k1, p.k2, p.cx, p.cy, p.pitch_deg, p.roll_deg, p.yaw_deg,
    p.cam_z, p.cam_x, p.min_v_px, p.bumper_v_edge, p.bumper_v_arch, p.pitch_trim, p.fuse_max_alpha,
    state.synthAlgo, uMin, uMax,
  ].join(',');
  if (g.meshSig === sig) return false;
  g.meshSig = sig;
  const gl = g.gl;
  const isV2 = state.synthAlgo === 'v2';

  // Build FuseMesh (24x28): V2 uses tight low-parallax near-bumper strip; V1 mirrors legacy v0.5.17
  const NX = 24, NY = 28, rows = NX + 1, cols = NY + 1, vCount = rows * cols;
  const verts = new Float32Array(vCount * 7);
  const valid = new Uint8Array(vCount), hasA = new Uint8Array(vCount), aboveB = new Uint8Array(vCount);
  const maxAlpha = isV2
    ? Math.min(0.74, Math.max(0.4, p.fuse_max_alpha || 0.74))
    : Math.max(0.4, Math.min(0.99, p.fuse_max_alpha || 0.98));

  for (let i = 0; i < rows; i++) {
    const t = i / NX;
    const dBeh = isV2
      ? 0.20 + (1.75 - 0.20) * Math.pow(t, 1.50)
      : 0.16 + (2.05 - 0.16) * Math.pow(t, 1.65);
    const xv = p.cam_x - dBeh;
    for (let j = 0; j < cols; j++) {
      const ty = -1 + 2 * j / NY;
      const yMax = isV2 ? 1.65 : 1.95;
      const yv = yMax * (0.65 * ty + 0.35 * ty * ty * ty);
      const idx = i * cols + j, b = idx * 7;
      verts[b] = xv; verts[b + 1] = yv;
      const uv = projectGround(dBeh, yv, p, p.pitch_trim || 0, 0);
      if (uv) {
        const uPx = uv[0], vPx = uv[1];
        const uN = Math.max(0, Math.min(1, uPx / 1280));
        const vN = Math.max(0, Math.min(1, 1 - vPx / 720));
        const sx = (uPx - 640) / 640;
        const bumperV = p.bumper_v_edge + p.bumper_v_arch * (1 - sx * sx);
        const margin = bumperV - vPx;
        const inB = (uPx >= uMin && uPx <= uMax && vPx >= p.min_v_px);
        const nearF = isV2 ? smoothstep(0.20, 0.36, dBeh) : smoothstep(0.16, 0.34, dBeh);
        const farF = isV2 ? (1 - smoothstep(1.20, 1.75, dBeh)) : (1 - smoothstep(1.45, 2.00, dBeh));
        const sideF = isV2 ? (1 - smoothstep(1.20, 1.65, Math.abs(yv))) : (1 - smoothstep(1.25, 1.90, Math.abs(yv)));
        const bmpF = Math.max(0, Math.min(1, margin / 14));
        const dq = isV2 ? ((dBeh - 0.58) / 0.55) : ((dBeh - 0.58) / 0.62);
        const yq = yv / (isV2 ? 1.15 : 1.35);
        const q = Math.exp(-(dq * dq) - 0.5 * (yq * yq)) * nearF * farF * sideF * bmpF;
        const qDepth = inB
          ? (isV2 ? Math.max(0.05, Math.min(0.95, 0.95 - 0.90 * q)) : Math.max(0.08, Math.min(0.95, 0.95 - 0.87 * q)))
          : 0.99;
        const ba = inB ? Math.min(maxAlpha, maxAlpha * nearF * farF * sideF * bmpF * (0.35 + 0.65 * Math.exp(-(dq * dq)))) : 0;
        verts[b + 2] = uN; verts[b + 3] = vN; verts[b + 4] = ba;
        verts[b + 5] = inB ? margin : Math.min(margin, -0.5); verts[b + 6] = qDepth;
        valid[idx] = inB ? 1 : 0; hasA[idx] = ba >= 0.01 ? 1 : 0; aboveB[idx] = margin > 0 ? 1 : 0;
      } else {
        verts[b + 5] = -1; verts[b + 6] = 0.99;
      }
    }
  }
  const fIdx = [];
  const emitTri = (a, b, c) => (valid[a] || valid[b] || valid[c]) && (hasA[a] || hasA[b] || hasA[c]) && (aboveB[a] || aboveB[b] || aboveB[c]);
  const used = new Uint8Array(vCount);
  for (let i = 0; i < NX; i++) for (let j = 0; j < NY; j++) {
    const v00 = i * cols + j, v10 = (i + 1) * cols + j, v01 = v00 + 1, v11 = v10 + 1;
    if (emitTri(v00, v10, v11)) { fIdx.push(v00, v10, v11); used[v00] = used[v10] = used[v11] = 1; }
    if (emitTri(v00, v11, v01)) { fIdx.push(v00, v11, v01); used[v00] = used[v11] = used[v01] = 1; }
  }
  let minXv = 1e9, maxXv = -1e9, minYv = 1e9, maxYv = -1e9;
  for (let i = 0; i < vCount; i++) if (used[i]) {
    minXv = Math.min(minXv, verts[i * 7]); maxXv = Math.max(maxXv, verts[i * 7]);
    minYv = Math.min(minYv, verts[i * 7 + 1]); maxYv = Math.max(maxYv, verts[i * 7 + 1]);
  }
  if (minXv > maxXv) { minXv = -3.35; maxXv = -0.95; minYv = -2.4; maxYv = 2.4; }
  g.fuseCorners = [[minXv, minYv], [maxXv, minYv], [minXv, maxYv], [maxXv, maxYv]];
  g.fuseIdxCount = fIdx.length;
  gl.bindVertexArray(null);
  gl.bindBuffer(gl.ARRAY_BUFFER, g.fuseVbo);
  gl.bufferData(gl.ARRAY_BUFFER, verts, gl.STATIC_DRAW);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, g.fuseIbo);
  gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, new Uint16Array(fIdx), gl.STATIC_DRAW);

  // Build WedgeMesh (16x20)
  const WNX = 16, WNY = 20, wR = WNX + 1, wC = WNY + 1, wCnt = wR * wC;
  const wV = new Float32Array(wCnt * 5);
  const wKeep = new Uint8Array(wCnt);
  const wMinV = Math.max(310, p.min_v_px);
  for (let i = 0; i < wR; i++) {
    const t = i / WNX;
    const dBeh = isV2
      ? 0.18 + (0.82 - 0.18) * Math.pow(t, 1.35)
      : 0.18 + (0.90 - 0.18) * Math.pow(t, 1.4);
    const xv = p.cam_x - dBeh;
    const ndcY = 2 * ((xv + 3.8) / 9.0) - 1;
    for (let j = 0; j < wC; j++) {
      const ty = -1 + 2 * j / WNY, yv = 1.20 * (0.65 * ty + 0.35 * ty * ty * ty);
      const ndcX = -yv / 4.0, idx = i * wC + j, b = idx * 5;
      wV[b] = ndcX; wV[b + 1] = ndcY;
      const uv = projectGround(dBeh, yv, p, p.pitch_trim || 0, 0);
      if (uv) {
        const uPx = uv[0], vPx = uv[1], sx = (uPx - 640) / 640;
        const margin = (p.bumper_v_edge + p.bumper_v_arch * (1 - sx * sx)) - vPx;
        const inB = (uPx >= Math.max(28, uMin) && uPx <= Math.min(1252, uMax) && vPx >= wMinV && margin > 0);
        const al = inB
          ? (isV2 ? 0.78 : 0.68)
            * smoothstep(0.18, isV2 ? 0.32 : 0.40, dBeh)
            * (1 - smoothstep(isV2 ? 0.50 : 0.48, isV2 ? 0.82 : 0.90, dBeh))
            * (1 - smoothstep(isV2 ? 0.75 : 0.65, isV2 ? 1.20 : 1.18, Math.abs(yv)))
            * Math.max(0, Math.min(1, margin / 14))
          : 0;
        wV[b + 2] = Math.max(0, Math.min(1, uPx / 1280));
        wV[b + 3] = Math.max(0, Math.min(1, 1 - vPx / 720));
        wV[b + 4] = al;
        wKeep[idx] = al >= 0.01 ? 1 : 0;
      }
    }
  }
  const wIdx = [];
  for (let i = 0; i < WNX; i++) for (let j = 0; j < WNY; j++) {
    const v00 = i * wC + j, v10 = (i + 1) * wC + j, v01 = v00 + 1, v11 = v10 + 1;
    if (wKeep[v00] || wKeep[v10] || wKeep[v11]) wIdx.push(v00, v10, v11);
    if (wKeep[v00] || wKeep[v11] || wKeep[v01]) wIdx.push(v00, v11, v01);
  }
  g.wedgeIdxCount = wIdx.length;
  gl.bindVertexArray(null);
  gl.bindBuffer(gl.ARRAY_BUFFER, g.wedgeVbo);
  gl.bufferData(gl.ARRAY_BUFFER, wV, gl.STATIC_DRAW);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, g.wedgeIbo);
  gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, new Uint16Array(wIdx), gl.STATIC_DRAW);
  return true;
}

// =========================================================================
// Client-side Ackermann Odometry Re-Integration (mirrors OdometryTracker.java)
// =========================================================================
function getV2ParamSig() {
  if (!state.session || !state.session.session_id) return '';
  const p = state.params;
  const keys = [
    'profile_id', 'fx', 'fy', 'k1', 'k2', 'cx', 'cy',
    'pitch_deg', 'yaw_deg', 'roll_deg', 'cam_z', 'cam_x',
    'pitch_trim', 'yaw_trim', 'min_v_px', 'bumper_v_edge', 'bumper_v_arch',
    'default_steer_ratio', 'camera_latency_ms', 'sas_offset_deg',
    'wheel_diff_weight_pct', 'wheelbase_m', 'effective_rear_track_m',
  ];
  return state.session.session_id + '::' + keys.map((k) =>
    k === 'profile_id' ? String(p[k] || 'de22ev') : Number(p[k] ?? 0).toFixed(5)
  ).join('|');
}

async function refreshV2Poses(silent) {
  if (!state.session || !state.session.session_id || state.synthAlgo !== 'v2') return;
  const sig = getV2ParamSig();
  if (state.v2Poses && state.v2Sig === sig) return;
  state.v2Pending = true;
  if (!silent) setStatus('✨ 새 합성 V2 폐루프 정합 계산 중...');
  try {
    const resp = await fetch('/api/compute_v2_poses', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ session_id: state.session.session_id, params: state.params }),
    });
    const data = await resp.json();
    if (!resp.ok) {
      if (!silent) setStatus('V2 계산 실패: ' + (data.error || resp.status), true);
      return;
    }
    state.v2Poses = data.poses;
    state.v2Sig = sig;
    state.v2Stats = data.stats || null;
    if (state.tab === 'replay') rebuildSessionMosaic();
    if (!silent && state.v2Stats) {
      setStatus(`V2 폐루프 완료 (${state.v2Stats.reg_keyframes}kf · 평균보정 ${state.v2Stats.mean_corr_cm}cm · ${state.v2Stats.elapsed_ms}ms)`);
    }
  } catch (err) {
    if (!silent) setStatus('V2 오류: ' + err, true);
  } finally {
    state.v2Pending = false;
  }
}

async function setSynthAlgo(mode) {
  state.synthAlgo = (mode === 'v1') ? 'v1' : 'v2';
  const b1 = document.getElementById('btnAlgoV1');
  const b2 = document.getElementById('btnAlgoV2');
  if (b1) b1.classList.toggle('active', state.synthAlgo === 'v1');
  if (b2) b2.classList.toggle('active', state.synthAlgo === 'v2');
  if (state.synthAlgo === 'v2' && state.session) {
    await refreshV2Poses(false);
  }
  if (state.tab === 'replay' && state.session) rebuildSessionMosaic();
  else renderAll();
  if (state.synthAlgo === 'v1') setStatus('기존 V1 개루프 합성으로 전환됨');
}

function integrateSessionOdometry() {
  if (!state.session) return;
  if (state.synthAlgo === 'v2' && state.v2Poses && state.v2Sig === getV2ParamSig()) {
    state.poses = state.v2Poses;
    return;
  }
  const p = state.params;
  const recs = state.session.records;
  const whl = [];
  const sasPts = [];
  let lastGear = 7;
  for (const r of recs) {
    if (r[1] === 2) lastGear = r[2];
    else if (r[1] === 1) sasPts.push([r[0], r[2]]);
    else if (r[1] === 0) whl.push({ t: r[0], fl: r[2], fr: r[3], rl: r[4], rr: r[5], g: lastGear });
  }
  if (!whl.length) return;

  // Build pose trajectory with trough-reversal filter, wheel-diff fusion, and optional V2 ABS tail cut
  const nW = whl.length;
  const ts = new Float64Array(nW), xs = new Float64Array(nW), ys = new Float64Array(nW);
  const psis = new Float64Array(nW), dss = new Float64Array(nW), cum = new Float64Array(nW);
  const revCnts = new Int32Array(nW), gears = new Int32Array(nW);
  const spds = new Float64Array(nW), sases = new Float64Array(nW);

  let si = 0;
  const sasAt = (t) => {
    if (!sasPts.length) return 0;
    while (si + 1 < sasPts.length && sasPts[si + 1][0] <= t) si++;
    return sasPts[si][1];
  };

  let sign = (whl[0].g === 5) ? 1 : -1;
  let x = 0, y = 0, psi = 0, totalDist = 0, revCnt = 0;
  let inAbsTail = false;
  const useAbsCut = (state.synthAlgo === 'v2');
  const wDiff = Math.max(0, Math.min(2.0, (p.wheel_diff_weight_pct ?? 45) / 100));
  const sr = Math.max(9, p.default_steer_ratio || 13.3);
  const sasOff = p.sas_offset_deg || 0;
  const wb = p.wheelbase_m || 2.7;
  const reEff = p.effective_rear_track_m || 1.515;

  for (let i = 0; i < nW; i++) {
    const w = whl[i];
    const vKph = 0.5 * (w.rl + w.rr);
    const sas = sasAt(w.t);
    const des = (w.g === 5) ? 1 : (w.g === 7 ? -1 : 0);
    if (des !== 0 && des !== sign) {
      let minV = vKph;
      for (let k = Math.max(0, i - 4); k <= Math.min(nW - 1, i + 4); k++) {
        minV = Math.min(minV, 0.5 * (whl[k].rl + whl[k].rr));
      }
      if (minV < 0.35 || vKph < 0.25) {
        sign = des;
        revCnt++;
        inAbsTail = false;
      }
    }
    if (useAbsCut && i > 0) {
      const prevV = 0.5 * (whl[i - 1].rl + whl[i - 1].rr);
      const dtTail = Math.max(0, Math.min(0.5, (w.t - whl[i - 1].t) / 1000));
      if (vKph > prevV + 0.05) inAbsTail = false;
      else if (dtTail > 0.01 && vKph < 0.75) {
        const v0 = prevV / 3.6, v1 = vKph / 3.6;
        if (v1 > 0.01 && v0 > v1) {
          const dinv = (1.0 / v1) - (1.0 / v0);
          if (dinv > 1e-4 && (dtTail / dinv) < 0.085) inAbsTail = true;
        }
      }
    }
    const vEff = (vKph < 0.20 || (useAbsCut && inAbsTail)) ? 0.0 : vKph;
    const vMps = vEff / 3.6;
    if (i > 0) {
      const dt = Math.max(0, Math.min(0.5, (w.t - whl[i - 1].t) / 1000));
      const ds = sign * vMps * dt;
      const delta = ((sas - sasOff) / sr) * Math.PI / 180;
      const omegaSas = (sign * vMps / wb) * Math.tan(delta);
      const omegaWhl = sign * ((w.rr - w.rl) / 3.6) / reEff;
      let omega = omegaSas;
      if (wDiff > 0.0 && vEff >= 1.2 && Math.abs(omegaSas) >= 0.04) {
        if (omegaWhl * omegaSas > 0.0
            && Math.abs(omegaWhl) >= 0.65 * Math.abs(omegaSas)
            && Math.abs(omegaWhl) <= 1.45 * Math.abs(omegaSas)) {
          const spdRamp = Math.min(1.0, (vEff - 1.2) / 1.3);
          const wWhl = wDiff * spdRamp;
          omega = (1.0 - wWhl) * omegaSas + wWhl * omegaWhl;
        }
      }
      const dPsi = omega * dt;
      const psiMid = psi + 0.5 * dPsi;
      x += ds * Math.cos(psiMid);
      y += ds * Math.sin(psiMid);
      psi += dPsi;
      totalDist += Math.abs(ds);
    }
    ts[i] = w.t; xs[i] = x; ys[i] = y; psis[i] = psi;
    cum[i] = totalDist; revCnts[i] = revCnt; gears[i] = w.g; spds[i] = vKph; sases[i] = sas;
  }

  // Sample pose at (frame.t_ms - camera_latency_ms)
  const lag = p.camera_latency_ms || 0;
  let wi = 0;
  state.poses = state.session.frames.map((fr) => {
    const qt = fr.t_ms - lag;
    while (wi + 1 < nW && ts[wi + 1] <= qt) wi++;
    const wj = Math.min(nW - 1, wi + 1);
    const a = (ts[wj] > ts[wi]) ? Math.max(0, Math.min(1, (qt - ts[wi]) / (ts[wj] - ts[wi]))) : 0;
    return {
      x: xs[wi] + a * (xs[wj] - xs[wi]),
      y: ys[wi] + a * (ys[wj] - ys[wi]),
      psi: psis[wi] + a * (psis[wj] - psis[wi]),
      cumDist: cum[wi] + a * (cum[wj] - cum[wi]),
      revCount: revCnts[wi],
      gear: gears[wi],
      speedKph: spds[wi],
      sasDeg: sases[wi],
    };
  });
}

function resetWorldFbo() {
  const g = state.gl;
  if (!g) return;
  const gl = g.gl;
  gl.bindFramebuffer(gl.FRAMEBUFFER, g.worldFbo);
  gl.disable(gl.SCISSOR_TEST);
  gl.clearColor(0, 0, 0, 0);
  gl.depthMask(true);
  gl.clearDepth(1.0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.bindFramebuffer(gl.FRAMEBUFFER, null);
  g.lastMinCx = -999999;
  g.depthRefDist = 0;
  g.lastRevCount = 0;
  g.pendingDepthClear = false;
  g.postRevSkip = 0;
  g.hasFused = false;
  g.lastFusePose = null;
  g.fusedKeyframes = 0;
}

function fusePoseIntoWorldFbo(pose, img) {
  const g = state.gl;
  const gl = g.gl;
  const p = state.params;
  uploadCamTexture(img);

  gl.bindFramebuffer(gl.FRAMEBUFFER, g.worldFbo);
  gl.viewport(0, 0, FBO_SIZE, FBO_SIZE);

  const cs = Math.cos(pose.psi), sn = Math.sin(pose.psi);
  const carCx = pose.x + 0.70 * cs, carCy = pose.y + 0.70 * sn;
  const minCx = Math.floor((carCx - ACTIVE_HALF_M) / CELL_M);
  const maxCx = Math.floor((carCx + ACTIVE_HALF_M) / CELL_M);
  const minCy = Math.floor((carCy - ACTIVE_HALF_M) / CELL_M);
  const maxCy = Math.floor((carCy + ACTIVE_HALF_M) / CELL_M);

  gl.disable(gl.BLEND);
  gl.disable(gl.DEPTH_TEST);
  gl.depthMask(true);
  gl.clearColor(0, 0, 0, 0);
  gl.clearDepth(1.0);
  const clearBits = gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT;
  if (g.lastMinCx === -999999 || Math.abs(minCx - g.lastMinCx) >= 32 || Math.abs(minCy - g.lastMinCy) >= 32) {
    gl.disable(gl.SCISSOR_TEST);
    gl.clear(clearBits);
    g.depthRefDist = pose.cumDist;
  } else {
    gl.enable(gl.SCISSOR_TEST);
    if (maxCx > g.lastMaxCx) for (let cx = Math.max(g.lastMaxCx + 1, minCx); cx <= maxCx; cx++) { gl.scissor((cx & 63) * CELL_PX, 0, CELL_PX, FBO_SIZE); gl.clear(clearBits); }
    if (minCx < g.lastMinCx) for (let cx = minCx; cx <= Math.min(g.lastMinCx - 1, maxCx); cx++) { gl.scissor((cx & 63) * CELL_PX, 0, CELL_PX, FBO_SIZE); gl.clear(clearBits); }
    if (maxCy > g.lastMaxCy) for (let cy = Math.max(g.lastMaxCy + 1, minCy); cy <= maxCy; cy++) { gl.scissor(0, (cy & 63) * CELL_PX, FBO_SIZE, CELL_PX); gl.clear(clearBits); }
    if (minCy < g.lastMinCy) for (let cy = minCy; cy <= Math.min(g.lastMinCy - 1, maxCy); cy++) { gl.scissor(0, (cy & 63) * CELL_PX, FBO_SIZE, CELL_PX); gl.clear(clearBits); }
    gl.disable(gl.SCISSOR_TEST);
  }
  g.lastMinCx = minCx; g.lastMaxCx = maxCx; g.lastMinCy = minCy; g.lastMaxCy = maxCy;

  const isV2 = (state.synthAlgo === 'v2');
  let depthBias = 0.50;
  if (!isV2) {
    const decay = p.depth_decay_per_m || 0.065;
    depthBias = 0.50 - decay * Math.max(0, pose.cumDist - g.depthRefDist);
    if (g.pendingDepthClear || depthBias < 0.05) {
      g.pendingDepthClear = false;
      gl.disable(gl.SCISSOR_TEST);
      gl.depthMask(true);
      gl.clearDepth(1.0);
      gl.clear(gl.DEPTH_BUFFER_BIT);
      g.depthRefDist = pose.cumDist;
      depthBias = 0.50;
    }
    if (pose.gear === 5 && depthBias < 0.50) depthBias = 0.50;
  } else {
    g.pendingDepthClear = false;
    depthBias = (pose.gear === 5) ? 0.25 : 0.0;
  }

  const wrap = (v) => v - Math.floor(v / WORLD_SIZE_M) * WORLD_SIZE_M;
  const baseX = wrap(pose.x), baseY = wrap(pose.y);
  let minWx = 1e9, maxWx = -1e9, minWy = 1e9, maxWy = -1e9;
  for (const [xv, yv] of g.fuseCorners) {
    const wx = baseX + cs * xv - sn * yv, wy = baseY + sn * xv + cs * yv;
    minWx = Math.min(minWx, wx); maxWx = Math.max(maxWx, wx);
    minWy = Math.min(minWy, wy); maxWy = Math.max(maxWy, wy);
  }

  const useDstOver = isV2 && pose.gear === 5;
  gl.enable(gl.BLEND);
  gl.enable(gl.DEPTH_TEST);
  gl.depthFunc(gl.LEQUAL);
  gl.depthMask(true);
  if (useDstOver) {
    gl.blendFunc(gl.ONE_MINUS_DST_ALPHA, gl.ONE);
  } else {
    gl.blendFuncSeparate(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA, gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
  }

  gl.useProgram(g.progFuse);
  gl.activeTexture(gl.TEXTURE0);
  gl.bindTexture(gl.TEXTURE_2D, g.camTex);
  gl.uniform1i(gl.getUniformLocation(g.progFuse, 'sCam'), 0);
  gl.uniform4f(gl.getUniformLocation(g.progFuse, 'uPoseBase'), baseX, baseY, cs, sn);
  gl.uniform1f(gl.getUniformLocation(g.progFuse, 'uCamX'), p.cam_x);
  const yawRad = (p.yaw_trim || 0) * Math.PI / 180;
  gl.uniform2f(gl.getUniformLocation(g.progFuse, 'uCamYawCS'), Math.cos(yawRad), Math.sin(yawRad));
  gl.uniform1f(gl.getUniformLocation(g.progFuse, 'uWorldSize'), WORLD_SIZE_M);
  gl.uniform1f(gl.getUniformLocation(g.progFuse, 'uDepthBias'), depthBias);
  gl.uniform1f(gl.getUniformLocation(g.progFuse, 'uPgsMask'), document.getElementById('chkPgsMask').checked ? 1.0 : 0.0);
  gl.uniform1f(gl.getUniformLocation(g.progFuse, 'uPremulOut'), useDstOver ? 1.0 : 0.0);
  gl.uniform1f(gl.getUniformLocation(g.progFuse, 'uZLockMode'), isV2 ? 1.0 : 0.0);

  gl.bindVertexArray(g.fuseVao);

  const tx0 = Math.floor(minWx / WORLD_SIZE_M), tx1 = Math.floor(maxWx / WORLD_SIZE_M);
  const ty0 = Math.floor(minWy / WORLD_SIZE_M), ty1 = Math.floor(maxWy / WORLD_SIZE_M);
  const uTile = gl.getUniformLocation(g.progFuse, 'uTileOffset');
  for (let tx = tx0; tx <= tx1; tx++) for (let ty = ty0; ty <= ty1; ty++) {
    gl.uniform2f(uTile, tx, ty);
    gl.drawElements(gl.TRIANGLES, g.fuseIdxCount, gl.UNSIGNED_SHORT, 0);
  }
  gl.bindVertexArray(null);
  gl.disable(gl.DEPTH_TEST);
  gl.disable(gl.BLEND);
  gl.bindFramebuffer(gl.FRAMEBUFFER, null);
}

function getNudgeFuseLimit(targetIdx) {
  if (!state.nudge || !state.nudge.active) return targetIdx;
  if (state.nudge.freezeMode === 'prev_frame') return Math.max(0, targetIdx - 1);
  const curPose = state.poses[targetIdx];
  const curRev = curPose ? curPose.revCount : 0;
  if (curRev >= 1) {
    let lastPrev = -1;
    for (let i = 0; i < targetIdx; i++) {
      if (state.poses[i] && state.poses[i].revCount < curRev) lastPrev = i;
    }
    if (lastPrev >= 0) return lastPrev;
  }
  return Math.max(0, targetIdx - 1);
}

function rebuildSessionMosaic() {
  if (!state.session || !state.gl) return;
  integrateSessionOdometry();
  ensureReplayMesh();
  resetWorldFbo();
  const targetIdx = Math.max(0, Math.min(state.session.frames.length - 1, state.frameIdx));
  const fuseLimit = getNudgeFuseLimit(targetIdx);
  const g = state.gl;
  for (let i = 0; i <= fuseLimit; i++) {
    const fr = state.session.frames[i];
    const img = state.frameImgs.get(fr.name);
    const pose = state.poses[i];
    if (!img || !pose) continue;
    if (pose.revCount !== g.lastRevCount) {
      g.lastRevCount = pose.revCount;
      if (pose.gear === 7 && state.synthAlgo !== 'v2') g.pendingDepthClear = true;
      g.postRevSkip = 2;
    }
    let doFuse = false;
    if (!g.hasFused) doFuse = true;
    else if (g.postRevSkip > 0) g.postRevSkip--;
    else if (pose.speedKph < 0.20) doFuse = false;
    else if (g.lastFusePose) {
      const dm = Math.hypot(pose.x - g.lastFusePose.x, pose.y - g.lastFusePose.y);
      const dy = Math.abs((pose.psi - g.lastFusePose.psi) * 180 / Math.PI);
      const thD = (state.synthAlgo === 'v2') ? 0.09 : 0.05;
      const thY = (state.synthAlgo === 'v2') ? 1.5 : 0.9;
      if (dm >= thD || dy >= thY) doFuse = true;
    }
    if (doFuse) {
      fusePoseIntoWorldFbo(pose, img);
      g.hasFused = true;
      g.lastFusePose = pose;
      g.fusedKeyframes++;
    }
  }
  renderAll();
}

function getEnhanceStrength() {
  const chk = document.getElementById('chkEnhance');
  const rng = document.getElementById('rngEnhance');
  if (!chk || !chk.checked) return 0.0;
  return Math.max(0, Math.min(1, (parseFloat(rng ? rng.value : '65') || 0) / 100));
}
function updateEnhanceLabel() {
  const chk = document.getElementById('chkEnhance');
  const rng = document.getElementById('rngEnhance');
  const lbl = document.getElementById('lblEnhance');
  if (!lbl) return;
  if (!chk || !chk.checked) lbl.textContent = 'OFF';
  else lbl.textContent = `${rng ? rng.value : '65'}%`;
}

// =========================================================================
// Main Render Pass (60fps Single BEV or Replay Display + 2D Overlays)
// =========================================================================
function renderAll() {
  if (!state.gl) return;
  const g = state.gl;
  const gl = g.gl;
  const p = state.params;
  const enhVal = getEnhanceStrength();

  // Draw camera background canvas (2D)
  const camBg = document.getElementById('camBgCanvas').getContext('2d');
  let activeCamSrc = state.camImage;
  let activePose = null;
  if (state.tab === 'replay' && state.session) {
    const fr = state.session.frames[state.frameIdx];
    activeCamSrc = state.frameImgs.get(fr.name) || state.camImage;
    activePose = state.poses[state.frameIdx] || null;
  }
  if (activeCamSrc) {
    camBg.drawImage(activeCamSrc, 0, 0, 1280, 720);
  }

  // Draw BEV WebGL2
  gl.bindFramebuffer(gl.FRAMEBUFFER, null);
  gl.viewport(0, 0, 640, 720);
  gl.disable(gl.DEPTH_TEST);
  gl.disable(gl.BLEND);

  if (state.tab === 'single') {
    if (activeCamSrc) uploadCamTexture(activeCamSrc);
    gl.useProgram(g.progSingle);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, g.camTex);
    gl.uniform1i(gl.getUniformLocation(g.progSingle, 'uCamTex'), 0);
    gl.uniform1fv(gl.getUniformLocation(g.progSingle, 'uCur[0]'), packParamArray(p));
    gl.uniform1fv(gl.getUniformLocation(g.progSingle, 'uDef[0]'), packParamArray(state.defaultParams));
    const spEn = document.getElementById('chkSplitCompare').checked ? 1.0 : 0.0;
    gl.uniform1f(gl.getUniformLocation(g.progSingle, 'uSplitEnable'), spEn);
    gl.uniform1f(gl.getUniformLocation(g.progSingle, 'uSplitX'), parseFloat(document.getElementById('numSplitPos').value) || 0.5);
    gl.uniform1f(gl.getUniformLocation(g.progSingle, 'uPgsMask'), document.getElementById('chkPgsMask').checked ? 1.0 : 0.0);
    gl.uniform2f(gl.getUniformLocation(g.progSingle, 'uValidU'), state.validUMin || 24, state.validUMax || 1255);
    gl.uniform1f(gl.getUniformLocation(g.progSingle, 'uEnhance'), enhVal);
    drawQuadWithProg(gl, g.quadVaoSingle);
  } else {
    if (ensureReplayMesh() && state.session) {
      rebuildSessionMosaic();
      return;
    }
    const pose = activePose || { x: 0, y: 0, psi: 0, cumDist: 0, gear: 7, speedKph: 0, sasDeg: 0 };
    const wrap = (v) => v - Math.floor(v / WORLD_SIZE_M) * WORLD_SIZE_M;
    gl.clearColor(0.06, 0.08, 0.11, 1.0);
    gl.clear(gl.COLOR_BUFFER_BIT);
    gl.useProgram(g.progBg);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, g.worldTex);
    gl.uniform1i(gl.getUniformLocation(g.progBg, 'sWorld'), 0);
    gl.uniform4f(gl.getUniformLocation(g.progBg, 'uPoseBase'), wrap(pose.x), wrap(pose.y), Math.cos(pose.psi), Math.sin(pose.psi));
    gl.uniform1f(gl.getUniformLocation(g.progBg, 'uWorldSize'), WORLD_SIZE_M);
    gl.uniform1f(gl.getUniformLocation(g.progBg, 'uEnhance'), enhVal);
    gl.uniform1f(gl.getUniformLocation(g.progBg, 'uFboSize'), FBO_SIZE);
    drawQuadWithProg(gl, g.quadVaoBg);

    if ((document.getElementById('chkLiveWedge').checked || (state.nudge && state.nudge.active))
        && g.wedgeIdxCount > 0 && activeCamSrc) {
      uploadCamTexture(activeCamSrc);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.useProgram(g.progWedge);
      gl.activeTexture(gl.TEXTURE0);
      gl.bindTexture(gl.TEXTURE_2D, g.camTex);
      gl.uniform1i(gl.getUniformLocation(g.progWedge, 'sCam'), 0);
      gl.uniform1f(gl.getUniformLocation(g.progWedge, 'uCamX'), p.cam_x);
      const yawR = (p.yaw_trim || 0) * Math.PI / 180;
      gl.uniform2f(gl.getUniformLocation(g.progWedge, 'uCamYawCS'), Math.cos(yawR), Math.sin(yawR));
      const nOn = !!(state.nudge && state.nudge.active);
      const nRad = nOn ? (state.nudge.dtheta_deg * Math.PI / 180) : 0;
      gl.uniform2f(gl.getUniformLocation(g.progWedge, 'uNudgeXY'), nOn ? state.nudge.dx_m : 0.0, nOn ? state.nudge.dy_m : 0.0);
      gl.uniform2f(gl.getUniformLocation(g.progWedge, 'uNudgeRotCS'), Math.cos(nRad), Math.sin(nRad));
      gl.uniform1f(gl.getUniformLocation(g.progWedge, 'uAlphaScale'), nOn ? state.nudge.alpha : 1.0);
      gl.uniform1f(gl.getUniformLocation(g.progWedge, 'uPgsMask'), document.getElementById('chkPgsMask').checked ? 1.0 : 0.0);
      gl.uniform1f(gl.getUniformLocation(g.progWedge, 'uInpaint'), (pose.cumDist < 0.30 && !nOn) ? 1.0 : 0.0);
      gl.uniform1f(gl.getUniformLocation(g.progWedge, 'uEnhance'), enhVal);
      gl.bindVertexArray(g.wedgeVao);
      gl.drawElements(gl.TRIANGLES, g.wedgeIdxCount, gl.UNSIGNED_SHORT, 0);
      gl.bindVertexArray(null);
      gl.disable(gl.BLEND);
    }
    const gMap = { 0: 'P', 5: 'D', 6: 'N', 7: 'R' };
    const algoTag = (state.synthAlgo === 'v2')
      ? `V2 폐루프${state.v2Stats ? ' (' + state.v2Stats.mean_corr_cm + 'cm)' : ''}`
      : 'V1 개루프';
    document.getElementById('replayHud').textContent =
      `${algoTag} | F${state.frameIdx + 1}/${state.session ? state.session.frames.length : 0} | G:${gMap[pose.gear] || pose.gear} ${pose.speedKph.toFixed(1)}kph | SAS:${pose.sasDeg.toFixed(0)}° | kf:${g.fusedKeyframes}`;
  }

  const glErr = gl.getError();
  if (glErr !== gl.NO_ERROR && !g.glErrorReported) {
    g.glErrorReported = true;
    const msg = 'WebGL2 오류 코드: 0x' + glErr.toString(16);
    console.error(msg);
    setStatus(msg, true);
  }

  drawCameraOverlay();
  drawBevOverlay(activePose);
  updateHudStrip();
}

function drawTag(ctx, x, y, text, textCol, borderCol) {
  ctx.save();
  ctx.font = 'bold 21px "Pretendard", "Malgun Gothic", sans-serif';
  const padX = 11, h = 32;
  const w = Math.ceil(ctx.measureText(text).width) + padX * 2;
  const bx = Math.max(10, Math.min(1270 - w, x));
  const by = Math.max(10, Math.min(710 - h, y));
  ctx.fillStyle = 'rgba(10, 14, 22, 0.92)';
  ctx.strokeStyle = borderCol || textCol;
  ctx.lineWidth = 2.0;
  ctx.beginPath();
  if (ctx.roundRect) ctx.roundRect(bx, by, w, h, 6);
  else ctx.rect(bx, by, w, h);
  ctx.fill();
  ctx.stroke();
  ctx.fillStyle = textCol;
  ctx.textBaseline = 'middle';
  ctx.fillText(text, bx + padX, by + h * 0.5 + 0.5);
  ctx.restore();
}

function drawCameraOverlay() {
  const ctx = document.getElementById('camOvCanvas').getContext('2d');
  ctx.clearRect(0, 0, 1280, 720);
  const p = state.params;
  const pt = p.pitch_trim || 0, yt = p.yaw_trim || 0;
  const showHelper = document.getElementById('chkHelperOverlay').checked;
  const step = state.helperStep || 2; // 1=좌우수평, 2=빨강노랑, 3=바닥11자, 4=범퍼저장
  const dBump = Math.max(0, (p.rear_overhang_m || 0.855) + (p.cam_x || -0.866));
  const pgsHalf = 0.5 * ((p.width_mirrors_m || 1.94) + 0.24);

  ctx.save();
  // Horizon cutoff & Bumper arch (spotlight on step 4)
  const hiCut = showHelper && step === 4;
  ctx.setLineDash([10, 7]);
  ctx.strokeStyle = hiCut ? '#E2E8F0' : 'rgba(139, 155, 176, 0.42)';
  ctx.lineWidth = hiCut ? 3.2 : 1.4;
  ctx.beginPath(); ctx.moveTo(0, p.min_v_px); ctx.lineTo(1280, p.min_v_px); ctx.stroke();

  ctx.strokeStyle = hiCut ? '#FB923C' : 'rgba(245, 158, 11, 0.65)';
  ctx.lineWidth = hiCut ? 3.6 : 1.8;
  ctx.beginPath();
  for (let u = 0; u <= 1280; u += 16) {
    const sx = (u - 640) / 640;
    const v = p.bumper_v_edge + p.bumper_v_arch * (1 - sx * sx);
    if (u === 0) ctx.moveTo(u, v); else ctx.lineTo(u, v);
  }
  ctx.stroke();

  if (hiCut) {
    drawTag(ctx, 20, p.min_v_px - 38, '상단 컷 (벽/하늘 아래로)', '#F1F5F9', '#94A3B8');
    drawTag(ctx, 20, p.bumper_v_edge - 40, '범퍼 컷 (범퍼 윗선 바로 위)', '#FDBA74', '#FB923C');
  }

  const drawCurve = (pts, col, lw, dash) => {
    ctx.beginPath();
    ctx.setLineDash(dash || []);
    let ok = false, mid = null;
    const validPts = [];
    for (const [d, y] of pts) {
      const uv = projectGround(d, y, p, pt, yt);
      if (!uv || uv[1] < 0 || uv[1] > 760) { ok = false; continue; }
      validPts.push(uv);
      if (!ok) { ctx.moveTo(uv[0], uv[1]); ok = true; } else ctx.lineTo(uv[0], uv[1]);
    }
    ctx.strokeStyle = col; ctx.lineWidth = lw; ctx.stroke();
    if (validPts.length) mid = validPts[Math.floor(validPts.length / 2)];
    return { mid, first: validPts[0] || null, last: validPts[validPts.length - 1] || null };
  };

  if (showHelper) {
    // Center axis + OEM car-width rails (spotlight on step 1, light reference on step 2)
    const hiYaw = step === 1;
    const centerPts = [];
    for (let d = 0.25 + dBump; d <= 3.5; d += 0.12) centerPts.push([d, 0]);
    const cRes = drawCurve(centerPts, hiYaw ? '#F8FAFC' : 'rgba(226, 232, 240, 0.25)', hiYaw ? 3.2 : 1.1, [8, 7]);
    if (hiYaw && cRes.last) {
      drawTag(ctx, cRes.last[0] - 55, cRes.last[1] - 38, '중앙축', '#F8FAFC', '#CBD5E1');
    }

    const railA = hiYaw ? 0.95 : (step === 2 ? 0.65 : 0.22);
    const railW = hiYaw ? 3.4 : (step === 2 ? 2.2 : 1.2);
    for (const sgn of [1, -1]) {
      const railPts = [];
      for (let d = 0.28 + dBump; d <= 2.35 + dBump; d += 0.12) railPts.push([d, sgn * pgsHalf]);
      const rRes = drawCurve(railPts, `rgba(192, 132, 252, ${railA})`, railW, [9, 6]);
      if (hiYaw && rRes.first) {
        drawTag(ctx, rRes.first[0] + (sgn > 0 ? -45 : -65), rRes.first[1] - 38,
          sgn > 0 ? '좌 차폭선' : '우 차폭선', '#E9D5FF', '#C084FC');
      }
    }

    // OEM Red (0.5m) & Yellow (1.0m, 2.0m) transverse distance bars (spotlight on step 2)
    const hiPgs = step === 2;
    const barDefs = [
      { d: 0.50 + dBump, col: hiPgs ? '#FF5C7C' : 'rgba(255, 92, 124, 0.35)', lw: hiPgs ? 4.2 : 1.4, tag: '0.5m 빨간선', side: 'right' },
      { d: 1.00 + dBump, col: hiPgs ? '#FDE047' : 'rgba(253, 224, 71, 0.35)', lw: hiPgs ? 3.8 : 1.4, tag: '1.0m 노란선', side: 'left' },
      { d: 2.00 + dBump, col: hiPgs ? '#FACC15' : 'rgba(250, 204, 21, 0.25)', lw: hiPgs ? 2.8 : 1.1, tag: '2.0m 끝선', side: 'right' },
    ];
    for (const b of barDefs) {
      const pts = [];
      for (let y = -pgsHalf; y <= pgsHalf + 0.01; y += pgsHalf / 8) pts.push([b.d, y]);
      const res = drawCurve(pts, b.col, b.lw, [12, 6]);
      if (hiPgs && res.mid) {
        const tx = b.side === 'left'
          ? Math.max(12, (res.first ? res.first[0] : res.mid[0]) - 150)
          : Math.min(1090, (res.last ? res.last[0] : res.mid[0]) + 10);
        drawTag(ctx, tx, res.mid[1] - 16, b.tag, b.col, b.col);
      }
    }
  }

  // Floor Parking Stall Lines (spotlight on step 3)
  const yL = (p.y_bay || 0) + 0.5 * (p.w_bay || 2.5);
  const yR = (p.y_bay || 0) - 0.5 * (p.w_bay || 2.5);
  const hiStall = showHelper && step === 3;
  for (const yr of [yL, yR]) {
    const colPts = [];
    for (let d = 0.2; d <= 4.5; d += 0.15) colPts.push([d, yr]);
    const stRes = drawCurve(colPts, hiStall ? '#23E4C5' : 'rgba(35, 228, 197, 0.45)', hiStall ? 4.0 : 1.6, []);
    if (hiStall && yr === yL && stRes.mid) {
      drawTag(ctx, stRes.mid[0] - 180, stRes.mid[1] - 16,
        `바닥 흰선 (${(p.w_bay || 2.5).toFixed(2)}m)`, '#23E4C5', '#23E4C5');
    }
  }
  if (!showHelper) {
    for (const d of [0.5, 1.0, 2.0, 3.0]) {
      const row = [];
      for (let y = -1.6; y <= 1.61; y += 0.2) row.push([d, y]);
      drawCurve(row, 'rgba(35, 228, 197, 0.35)', 1.3, []);
    }
  }

  // Control Pins (Yellow observed click + Cyan predicted model position)
  ctx.setLineDash([]);
  state.pins.forEach((pin, idx) => {
    const pred = projectGround(pin.d_beh, pin.y_veh, p, pt, yt);
    if (pred) {
      ctx.strokeStyle = '#23E4C5'; ctx.lineWidth = 2.0;
      ctx.beginPath(); ctx.moveTo(pin.u, pin.v); ctx.lineTo(pred[0], pred[1]); ctx.stroke();
      ctx.fillStyle = '#23E4C5';
      ctx.beginPath(); ctx.arc(pred[0], pred[1], 5, 0, Math.PI * 2); ctx.fill();
    }
    ctx.fillStyle = '#F59E0B';
    ctx.beginPath(); ctx.arc(pin.u, pin.v, 8, 0, Math.PI * 2); ctx.fill();
    ctx.strokeStyle = '#0B0E14'; ctx.lineWidth = 2.0; ctx.stroke();
    ctx.fillStyle = '#F59E0B'; ctx.font = 'bold 18px monospace';
    ctx.fillText(`#${idx + 1}`, pin.u + 12, pin.v - 8);
  });

  // Active 4-Click Guided Crosshairs
  if (state.guidedPick && state.guidedPick.pts.length) {
    state.guidedPick.pts.forEach((ptClick, i) => {
      ctx.strokeStyle = '#FDE047';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.arc(ptClick.u, ptClick.v, 14, 0, Math.PI * 2);
      ctx.moveTo(ptClick.u - 20, ptClick.v); ctx.lineTo(ptClick.u + 20, ptClick.v);
      ctx.moveTo(ptClick.u, ptClick.v - 20); ctx.lineTo(ptClick.u, ptClick.v + 20);
      ctx.stroke();
      drawTag(ctx, ptClick.u + 16, ptClick.v - 34, `${i + 1}`, '#FDE047', '#F59E0B');
    });
  }
  ctx.restore();
}

function drawBevOverlay(pose) {
  const ctx = document.getElementById('bevOvCanvas').getContext('2d');
  ctx.clearRect(0, 0, 640, 720);
  const p = state.params;
  const pxPerM = 80.0; // 640x720 spans x in [-3.8..+5.2], y in [-4.0..+4.0]
  const toScreen = (xv, yv) => [(4.0 - yv) * pxPerM, (5.2 - xv) * pxPerM];

  // 1m Grid
  ctx.strokeStyle = 'rgba(61, 82, 107, 0.35)';
  ctx.lineWidth = 1;
  for (let x = -3; x <= 5; x++) {
    const [, py] = toScreen(x, 0);
    ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(640, py); ctx.stroke();
  }
  for (let y = -3; y <= 3; y++) {
    const [px] = toScreen(0, y);
    ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, 720); ctx.stroke();
  }

  // W_bay parallel vertical stall guides + color-coded rear distance ticks
  const wBay = p.w_bay || 2.50, yBay = p.y_bay || 0;
  const [xL] = toScreen(0, yBay + 0.5 * wBay);
  const [xR] = toScreen(0, yBay - 0.5 * wBay);
  const showHelper = document.getElementById('chkHelperOverlay').checked;
  const step = state.helperStep || 2;
  const dBump = Math.max(0, (p.rear_overhang_m || 0.855) + (p.cam_x || -0.866));
  const hiStall = showHelper && (step === 3 || step === 4);

  ctx.save();
  ctx.strokeStyle = hiStall ? '#23E4C5' : 'rgba(35, 228, 197, 0.72)';
  ctx.lineWidth = hiStall ? 2.6 : 1.5;
  ctx.setLineDash([6, 4]);
  ctx.beginPath(); ctx.moveTo(xL, 46); ctx.lineTo(xL, 700); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(xR, 46); ctx.lineTo(xR, 700); ctx.stroke();

  const ticks = [
    { d: 0.5 + dBump, col: '#FF5C7C', lbl: '0.5m 빨강' },
    { d: 1.0 + dBump, col: '#FDE047', lbl: '1.0m 노랑' },
    { d: 2.0 + dBump, col: '#F59E0B', lbl: '2.0m' },
    { d: 3.0 + dBump, col: '#94A3B8', lbl: '3.0m' },
  ];
  ctx.setLineDash([4, 4]);
  ctx.font = 'bold 13px "Pretendard", "Malgun Gothic", monospace';
  for (const tk of ticks) {
    const [, py] = toScreen(p.cam_x - tk.d, 0);
    if (py > 46 && py < 706) {
      ctx.strokeStyle = tk.col;
      ctx.lineWidth = (tk.d < 1.2 && showHelper && step === 2) ? 2.4 : 1.3;
      ctx.beginPath(); ctx.moveTo(xL, py); ctx.lineTo(xR, py); ctx.stroke();
      const tw = ctx.measureText(tk.lbl).width + 10;
      ctx.fillStyle = 'rgba(10, 14, 22, 0.86)';
      ctx.fillRect(xR + 6, py - 9, tw, 18);
      ctx.fillStyle = tk.col;
      ctx.fillText(tk.lbl, xR + 11, py + 4);
    }
  }
  if (showHelper && (step === 3 || (step === 4 && state.tab === 'replay'))) {
    const hint = step === 3
      ? '바닥 흰선이 청록 점선과 11자(∥) 평행인지 보세요'
      : '주행 시 바닥선 이음새가 엇갈리면 조향비·지연 조절';
    ctx.font = 'bold 13.5px "Pretendard", "Malgun Gothic", sans-serif';
    const hw = Math.min(612, ctx.measureText(hint).width + 20);
    ctx.fillStyle = 'rgba(10, 14, 22, 0.90)';
    ctx.strokeStyle = '#23E4C5';
    ctx.lineWidth = 1.4;
    ctx.fillRect(14, 10, hw, 26);
    ctx.strokeRect(14, 10, hw, 26);
    ctx.fillStyle = '#23E4C5';
    ctx.fillText(hint, 24, 27);
  }
  ctx.restore();

  // Ackermann wheel path arcs in Replay mode
  if (pose && (pose.gear === 5 || pose.gear === 7)) {
    const dir = (pose.gear === 5) ? 1 : -1;
    const baseX = (pose.gear === 5) ? (p.wheelbase_m + 0.05) : (-p.rear_overhang_m - 0.05);
    const halfT = 0.5 * p.track_m;
    const sr = Math.max(9, p.default_steer_ratio || 13.3);
    const delta = ((pose.sasDeg - (p.sas_offset_deg || 0)) / sr) * Math.PI / 180;
    ctx.strokeStyle = (pose.gear === 5) ? 'rgba(51, 214, 240, 0.85)' : 'rgba(255, 194, 46, 0.88)';
    ctx.lineWidth = 2.4;
    for (const sgn of [-1, 1]) {
      ctx.beginPath();
      for (let s = 0; s <= 20; s++) {
        const d = (s / 20) * 2.1;
        let ax, ay;
        if (Math.abs(delta) < 0.008) {
          ax = baseX + dir * d; ay = sgn * halfT;
        } else {
          const R = p.wheelbase_m / Math.tan(delta);
          const rw = R - sgn * halfT;
          const th = (dir * d) / Math.max(0.6, Math.abs(R)) * (R >= 0 ? 1 : -1);
          const endX = (pose.gear === 5) ? p.wheelbase_m : -p.rear_overhang_m;
          ax = endX + rw * Math.sin(th);
          ay = R - rw * Math.cos(th);
        }
        const [sx, sy] = toScreen(ax, ay);
        if (s === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
      }
      ctx.stroke();
    }
  }

  // Exact Vehicle Body Footprint + Mirrors + Camera Marker
  const [cL, cTop] = toScreen(p.wheelbase_m + p.front_overhang_m, 0.5 * p.width_mirrors_m);
  const [cR, cBot] = toScreen(-p.rear_overhang_m, -0.5 * p.width_mirrors_m);
  const bw = cR - cL, bh = cBot - cTop;
  ctx.fillStyle = 'rgba(20, 27, 38, 0.86)';
  ctx.strokeStyle = '#94A3B8';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.roundRect(cL, cTop, bw, bh, 22);
  ctx.fill(); ctx.stroke();

  // Rear axle marker + camera lens dot
  const [axL, axY] = toScreen(0, 0.5 * p.rear_track_m);
  const [axR] = toScreen(0, -0.5 * p.rear_track_m);
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.45)'; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(axL, axY); ctx.lineTo(axR, axY); ctx.stroke();

  const [camSx, camSy] = toScreen(p.cam_x, 0);
  ctx.fillStyle = '#F59E0B';
  ctx.beginPath(); ctx.arc(camSx, camSy, 5, 0, Math.PI * 2); ctx.fill();

  // Active Live-Wedge Offset Adjustment cue
  if (state.nudge && state.nudge.active && state.tab === 'replay') {
    const n = state.nudge;
    const rad = (n.dtheta_deg || 0) * Math.PI / 180;
    const cn = Math.cos(rad), sn = Math.sin(rad);
    const boxCorners = [
      [p.cam_x - 0.25, +1.45], [p.cam_x - 0.25, -1.45],
      [p.cam_x - 1.95, -1.45], [p.cam_x - 1.95, +1.45],
    ];
    ctx.save();
    ctx.strokeStyle = 'rgba(251, 146, 60, 0.92)';
    ctx.lineWidth = 2.0;
    ctx.setLineDash([7, 5]);
    ctx.beginPath();
    boxCorners.forEach(([bx, by], idx) => {
      const rx = bx - p.cam_x;
      const sxm = p.cam_x + cn * rx - sn * by + n.dx_m;
      const sym = sn * rx + cn * by + n.dy_m;
      const [pxc, pyc] = toScreen(sxm, sym);
      if (idx === 0) ctx.moveTo(pxc, pyc); else ctx.lineTo(pxc, pyc);
    });
    ctx.closePath();
    ctx.stroke();
    const latTxt = formatNudgeLatText(n.dy_m);
    const pill = `드래그 / ← → 키로 바닥선 맞춤 | 좌우: ${latTxt}`;
    ctx.font = 'bold 13px "Pretendard", "Malgun Gothic", sans-serif';
    const pw = Math.min(612, ctx.measureText(pill).width + 20);
    ctx.fillStyle = 'rgba(11, 14, 20, 0.92)';
    ctx.strokeStyle = '#FB923C';
    ctx.setLineDash([]);
    ctx.lineWidth = 1.6;
    ctx.fillRect(14, 42, pw, 25);
    ctx.strokeRect(14, 42, pw, 25);
    ctx.fillStyle = '#FED7AA';
    ctx.fillText(pill, 24, 59);
    ctx.restore();
  }

  // Before/After Curtain labels
  if (state.tab === 'single' && document.getElementById('chkSplitCompare').checked) {
    const sx = (parseFloat(document.getElementById('numSplitPos').value) || 0.5) * 640;
    ctx.fillStyle = 'rgba(11, 14, 20, 0.8)';
    ctx.fillRect(10, 10, 128, 22);
    ctx.fillRect(Math.min(500, sx + 8), 10, 128, 22);
    ctx.fillStyle = '#8B9BB0'; ctx.font = 'bold 11px sans-serif';
    ctx.fillText('BEFORE (기본값)', 18, 25);
    ctx.fillStyle = '#23E4C5';
    ctx.fillText('AFTER (현재 보정)', Math.min(508, sx + 16), 25);
  }
}

function updateHudStrip() {
  const p = state.params;
  const effP = p.pitch_deg + (p.pitch_trim || 0);
  const effY = p.yaw_deg + (p.yaw_trim || 0);
  document.getElementById('hudLeft').innerHTML =
    `Profile: <strong>${p.profile_id}</strong> | Pitch: <strong>${p.pitch_deg.toFixed(2)}&deg;</strong> (trim ${effP.toFixed(2)}&deg;) | `
    + `Yaw: <strong>${p.yaw_deg.toFixed(2)}&deg;</strong> (net ${effY.toFixed(2)}&deg;) | Z: <strong>${p.cam_z.toFixed(3)}m</strong> | X: <strong>${p.cam_x.toFixed(3)}m</strong>`;
}

// =========================================================================
// Inspector Builder & State Sync
// =========================================================================
const CONTROL_BY_KEY = {};
for (const secKey of Object.keys(CONTROL_DEFS)) {
  for (const d of CONTROL_DEFS[secKey]) CONTROL_BY_KEY[d.key] = d;
}

function updateUndoBtn() {
  const btn = document.getElementById('btnUndo');
  if (!btn) return;
  const n = state.undoStack.length;
  btn.disabled = n === 0;
  btn.textContent = n ? `↩ 방금 취소 (${n})` : '↩ 방금 취소';
}

function pushUndo() {
  state.undoStack.push(Object.assign({}, state.params));
  if (state.undoStack.length > 25) state.undoStack.shift();
  updateUndoBtn();
}

function undoLastChange() {
  if (!state.undoStack.length) return;
  const prev = state.undoStack.pop();
  Object.assign(state.params, prev);
  updateUndoBtn();
  syncControlsFromParams();
  if (state.tab === 'replay' && state.session) {
    if (state.synthAlgo === 'v2') refreshV2Poses(true);
    else rebuildSessionMosaic();
  } else {
    renderAll();
  }
  setStatus('직전 값으로 되돌렸습니다');
}

function resetAllToDefault() {
  pushUndo();
  state.params = Object.assign({}, state.defaultParams);
  syncControlsFromParams();
  if (state.tab === 'replay' && state.session) {
    if (state.synthAlgo === 'v2') refreshV2Poses(true);
    else rebuildSessionMosaic();
  } else {
    renderAll();
  }
  setStatus('기본값으로 초기화했습니다');
}

function nudgeParam(key, delta) {
  const def = CONTROL_BY_KEY[key];
  const cur = Number(state.params[key] ?? 0);
  let next = cur + delta;
  if (def) next = Math.max(def.min, Math.min(def.max, next));
  pushUndo();
  state.params[key] = next;
  syncControlsFromParams();
  if (state.tab === 'replay' && state.session) scheduleReplayRebuild();
  else renderAll();
}

function setUiMode(mode) {
  state.uiMode = mode === 'expert' ? 'expert' : 'simple';
  document.getElementById('btnModeSimple').classList.toggle('active', state.uiMode === 'simple');
  document.getElementById('btnModeExpert').classList.toggle('active', state.uiMode === 'expert');
  document.getElementById('simpleWrap').classList.toggle('hidden', state.uiMode !== 'simple');
  document.getElementById('expertWrap').classList.toggle('hidden', state.uiMode !== 'expert');
}

function buildSectionControls(secKey, containerId) {
  const host = document.getElementById(containerId);
  host.innerHTML = '';
  for (const def of CONTROL_DEFS[secKey]) {
    const row = document.createElement('div');
    row.className = 'ctrl';
    row.dataset.key = def.key;
    row.innerHTML = `
      <span class="ctrl-lbl">${def.label}</span>
      <span class="ctrl-val">
        <button class="btn btn-sm" data-k="${def.key}" data-d="${-def.step}">-</button>
        <input type="number" id="num_${def.key}" min="${def.min}" max="${def.max}" step="${def.step}">
        <button class="btn btn-sm" data-k="${def.key}" data-d="${def.step}">+</button>
      </span>
      <input class="ctrl-rng" type="range" id="rng_${def.key}" min="${def.min}" max="${def.max}" step="${def.step}">
    `;
    host.appendChild(row);
    const numEl = row.querySelector(`#num_${def.key}`);
    const rngEl = row.querySelector(`#rng_${def.key}`);
    const commit = (v, withUndo) => {
      if (!Number.isFinite(v)) return;
      if (withUndo) pushUndo();
      state.params[def.key] = v;
      syncControlsFromParams();
      if (state.tab === 'replay' && state.session) scheduleReplayRebuild();
      else renderAll();
    };
    rngEl.addEventListener('pointerdown', () => pushUndo());
    rngEl.addEventListener('input', () => commit(parseFloat(rngEl.value), false));
    numEl.addEventListener('change', () => commit(parseFloat(numEl.value), true));
    row.querySelectorAll('button').forEach((b) => {
      b.addEventListener('click', () => commit((parseFloat(state.params[def.key]) || 0) + parseFloat(b.dataset.d), true));
    });
  }
}

function syncControlsFromParams() {
  for (const secKey of Object.keys(CONTROL_DEFS)) {
    for (const def of CONTROL_DEFS[secKey]) {
      const val = Number(state.params[def.key] ?? 0);
      const numEl = document.getElementById('num_' + def.key);
      const rngEl = document.getElementById('rng_' + def.key);
      if (numEl) numEl.value = val.toFixed(def.dec);
      if (rngEl) rngEl.value = Math.max(def.min, Math.min(def.max, val));
      const wNum = document.getElementById('wiz_num_' + def.key);
      const wRng = document.getElementById('wiz_rng_' + def.key);
      if (wNum) wNum.value = val.toFixed(def.dec);
      if (wRng) wRng.value = Math.max(def.min, Math.min(def.max, val));
    }
  }
}

function applyPreset(pid, keepImage) {
  const base = state.profiles[pid];
  if (!base) return;
  state.profileId = pid;
  document.getElementById('presetSelect').value = pid;
  const full = Object.assign({}, EXTRA_DEFAULTS, base, {
    pitch_trim: base.default_pitch_trim ?? 2.0,
    yaw_trim: base.default_yaw_trim ?? -2.0,
  });
  state.defaultParams = Object.assign({}, full);
  state.params = Object.assign({}, full);
  syncControlsFromParams();
  if (!keepImage) {
    state.camImage = buildSyntheticCameraCanvas(state.params);
  }
  if (state.tab === 'replay' && state.session) {
    rebuildSessionMosaic();
  } else {
    renderAll();
  }
  setStatus(`프로파일 로드됨: ${base.display_name}`);
}

function scheduleReplayRebuild() {
  if (state.rebuildTimer) clearTimeout(state.rebuildTimer);
  renderAll();
  state.rebuildTimer = setTimeout(() => {
    state.rebuildTimer = null;
    if (state.tab === 'replay' && state.session) {
      if (state.synthAlgo === 'v2') refreshV2Poses(true);
      else rebuildSessionMosaic();
    }
  }, state.synthAlgo === 'v2' ? 140 : 90);
}

function resetSection(secKey) {
  for (const def of CONTROL_DEFS[secKey]) {
    state.params[def.key] = state.defaultParams[def.key];
  }
  syncControlsFromParams();
  if (state.tab === 'replay' && state.session) rebuildSessionMosaic();
  else renderAll();
}

// =========================================================================
// Pins & Auto-Fit Optimization
// =========================================================================
function renderPinList() {
  const host = document.getElementById('pinList');
  host.innerHTML = '';
  state.pins.forEach((pin, idx) => {
    const el = document.createElement('div');
    el.className = 'pin-item';
    el.innerHTML = `
      <span class="pin-badge">#${idx + 1}</span>
      <input type="number" step="0.05" value="${pin.d_beh.toFixed(2)}" title="후방 거리 dBeh (m)">
      <input type="number" step="0.05" value="${pin.y_veh.toFixed(2)}" title="좌(+)/우(-) 편차 yVeh (m)">
      <button class="btn btn-sm" title="삭제">&times;</button>
    `;
    const inputs = el.querySelectorAll('input');
    inputs[0].addEventListener('change', () => { pin.d_beh = parseFloat(inputs[0].value) || 0.5; drawCameraOverlay(); });
    inputs[1].addEventListener('change', () => { pin.y_veh = parseFloat(inputs[1].value) || 0.0; drawCameraOverlay(); });
    el.querySelector('button').addEventListener('click', () => {
      state.pins.splice(idx, 1); renderPinList(); drawCameraOverlay();
    });
    host.appendChild(el);
  });
}

function clearPins() { state.pins = []; renderPinList(); drawCameraOverlay(); }

function addPresetStallPins() {
  const halfW = 0.5 * (state.params.w_bay || 2.50);
  const targets = [[0.6, halfW], [0.6, -halfW], [1.4, halfW], [1.4, -halfW], [2.4, halfW], [2.4, -halfW]];
  state.pins = targets.map(([d, y]) => {
    const uv = projectGround(d, y, state.params, state.params.pitch_trim || 0, state.params.yaw_trim || 0) || [640, 480];
    return { u: uv[0], v: uv[1], d_beh: d, y_veh: y };
  });
  renderPinList(); drawCameraOverlay();
  setStatus('2.5m 주차칸 6개 제어점 배치 완료 — 핀이나 좌표를 맞춰 Auto-Fit을 실행하세요');
}

async function runAutoFit() {
  if (state.pins.length < 3) {
    setStatus('최소 3개 이상 핀을 찍어주세요', true);
    return;
  }
  const free = ['pitch_deg', 'yaw_deg', 'roll_deg', 'fx', 'fy', 'cx', 'cy'];
  if (!document.getElementById('chkLockCamZ').checked) free.push('cam_z');
  if (!document.getElementById('chkLockDistortion').checked) { free.push('k1', 'k2'); }
  setStatus('Auto-Fit 최적화 계산 중...');
  const resp = await fetch('/api/autofit', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ points: state.pins, params: state.params, free_keys: free }),
  });
  const data = await resp.json();
  if (!resp.ok) {
    setStatus('Auto-Fit 실패: ' + (data.error || resp.status), true);
    return;
  }
  pushUndo();
  Object.assign(state.params, data.params);
  syncControlsFromParams();
  renderAll();
  document.getElementById('hudRight').innerHTML =
    `W_bay: <strong>${(state.params.w_bay || 2.5).toFixed(2)}m</strong> | Auto-Fit RMSE: <strong>${data.rmse_px} px</strong> (${data.nfev} evals)`;
  setStatus(`Auto-Fit 완료: RMSE = ${data.rmse_px} px`);
}

// =========================================================================
// Upload, Session Load, Export / Import
// =========================================================================
function setStatus(msg, isErr) {
  const el = document.getElementById('statusText');
  el.textContent = msg;
  el.style.color = isErr ? '#F87171' : '#23E4C5';
}

function setProgress(frac) {
  const wrap = document.getElementById('loadProgWrap');
  const bar = document.getElementById('loadProgBar');
  if (!wrap || !bar) return;
  if (!frac || frac <= 0) {
    wrap.classList.add('hidden');
    bar.style.width = '0%';
  } else {
    wrap.classList.remove('hidden');
    bar.style.width = `${Math.min(100, Math.round(frac * 100))}%`;
  }
}

function buildOverridePayload() {
  const p = state.params;
  return {
    enabled: true,
    profile_id: state.profileId,
    fx: Number(p.fx.toFixed(4)),
    fy: Number(p.fy.toFixed(4)),
    k1: Number(p.k1.toFixed(4)),
    k2: Number(p.k2.toFixed(4)),
    cx: Number(p.cx.toFixed(4)),
    cy: Number(p.cy.toFixed(4)),
    pitch_deg: Number(p.pitch_deg.toFixed(4)),
    roll_deg: Number(p.roll_deg.toFixed(4)),
    yaw_deg: Number(p.yaw_deg.toFixed(4)),
    cam_z: Number(p.cam_z.toFixed(4)),
    cam_x: Number(p.cam_x.toFixed(4)),
    min_v_px: Number(p.min_v_px.toFixed(2)),
    bumper_v_edge: Number(p.bumper_v_edge.toFixed(2)),
    bumper_v_arch: Number(p.bumper_v_arch.toFixed(2)),
    wheelbase_m: Number(p.wheelbase_m.toFixed(4)),
    track_m: Number(p.track_m.toFixed(4)),
    rear_track_m: Number(p.rear_track_m.toFixed(4)),
    effective_rear_track_m: Number(p.effective_rear_track_m.toFixed(4)),
    rear_overhang_m: Number(p.rear_overhang_m.toFixed(4)),
    front_overhang_m: Number(p.front_overhang_m.toFixed(4)),
    width_mirrors_m: Number(p.width_mirrors_m.toFixed(4)),
    default_steer_ratio: Number(p.default_steer_ratio.toFixed(4)),
  };
}

function downloadOverride() {
  const json = JSON.stringify(buildOverridePayload(), null, 2) + '\n';
  const blob = new Blob([json], { type: 'application/json' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = 'cal_override.json';
  a.click();
  setStatus('cal_override.json 다운로드 — USB:\\VAV_PROBE\\cal_override.json 에 복사하세요');
}

async function saveLocalOverride() {
  const resp = await fetch('/api/save_local', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(buildOverridePayload()),
  });
  const d = await resp.json();
  if (resp.ok) setStatus(`저장됨: ${d.path} (${d.bytes} B)`);
  else setStatus('저장 실패: ' + (d.error || resp.status), true);
}

function copyJavaParams() {
  const p = buildOverridePayload();
  const txt = `${p.fx}f, ${p.fy}f, ${p.k1}f, ${p.k2}f, ${p.cx}f, ${p.cy}f, ${p.pitch_deg}f, ${p.roll_deg}f, ${p.yaw_deg}f, ${p.cam_z}f, ${p.cam_x}f, ${p.min_v_px}f, ${p.bumper_v_edge}f, ${p.bumper_v_arch}f`;
  navigator.clipboard.writeText(txt).then(
    () => setStatus('VehicleProfile Java 상수 복사됨'),
    () => setStatus(txt)
  );
}

async function loadImageFromFile(file) {
  try {
    setStatus(`이미지/영상 디코딩 중: ${file.name}...`);
    setProgress(0.2);
    const split = document.getElementById('chkSplitCrop').checked ? '1' : '0';
    const resp = await fetch('/api/upload_image?name=' + encodeURIComponent(file.name) + '&split_crop=' + split, {
      method: 'POST', body: file,
    });
    const d = await resp.json();
    if (!resp.ok) { setProgress(0); setStatus(d.error || '이미지 로드 실패', true); return; }
    state.validUMin = d.valid_u_min || 24;
    state.validUMax = d.valid_u_max || 1255;
    if (d.is_video) {
      state.uploadVideo = { id: d.video_id, name: d.source_name, duration: d.duration_sec || 10 };
      const vs = document.getElementById('videoScrub');
      vs.max = Math.max(0.1, d.duration_sec || 10);
      vs.value = d.t_sec || 0;
      document.getElementById('videoTimeText').textContent = `${Number(d.t_sec || 0).toFixed(1)}s / ${Number(d.duration_sec || 0).toFixed(1)}s`;
      document.getElementById('videoBar').classList.add('visible');
    } else {
      state.uploadVideo = null;
      document.getElementById('videoBar').classList.remove('visible');
    }
    const img = new Image();
    img.onload = () => {
      state.camImage = img;
      const splitNote = d.is_split ? ' [좌측 카메라 자동복원]' : '';
      document.getElementById('camMetaText').textContent = `${file.name} (${d.orig_w}x${d.orig_h} → 1280x720${splitNote})`;
      setProgress(0);
      renderAll();
      setStatus(`로드 완료: ${file.name}`);
    };
    img.onerror = () => { setProgress(0); setStatus('이미지 렌더링 오류', true); };
    img.src = d.data_url;
  } catch (err) {
    setProgress(0);
    setStatus('로드 오류: ' + err, true);
  }
}

async function seekUploadedVideo(tSec) {
  if (!state.uploadVideo) return;
  const split = document.getElementById('chkSplitCrop').checked ? '1' : '0';
  const t = Math.max(0, Math.min(state.uploadVideo.duration, tSec));
  const url = `/api/upload_mp4_frame?id=${encodeURIComponent(state.uploadVideo.id)}&t_sec=${t.toFixed(2)}&split_crop=${split}`;
  const resp = await fetch(url);
  const d = await resp.json();
  if (!resp.ok) { setStatus(d.error || '프레임 탐색 실패', true); return; }
  state.validUMin = d.valid_u_min || 24;
  state.validUMax = d.valid_u_max || 1255;
  document.getElementById('videoScrub').value = d.t_sec;
  document.getElementById('videoTimeText').textContent = `${Number(d.t_sec).toFixed(1)}s / ${Number(d.duration_sec).toFixed(1)}s`;
  const img = new Image();
  img.onload = () => { state.camImage = img; renderAll(); };
  img.src = d.data_url;
}

function nudgeVideoSec(dt) {
  if (!state.uploadVideo) return;
  const cur = parseFloat(document.getElementById('videoScrub').value) || 0;
  seekUploadedVideo(cur + dt);
}

function togglePairModal(force) {
  const bar = document.getElementById('pairBar');
  const show = (typeof force === 'boolean') ? force : !bar.classList.contains('visible');
  bar.classList.toggle('visible', show);
}

async function applyLoadedSessionPayload(s) {
  state.session = s;
  state.frameImgs.clear();
  state.validUMin = s.valid_u_min || 24;
  state.validUMax = s.valid_u_max || 1255;
  if (s.detected_profile && s.detected_profile !== state.profileId) {
    applyPreset(s.detected_profile, true);
  }
  const total = s.frames.length;
  const scrub = document.getElementById('frameScrub');
  scrub.max = Math.max(0, total - 1);

  let loaded = 0;
  let done = 0;
  let cursor = 0;
  const workers = Math.min(6, Math.max(1, total));
  setProgress(0.05);

  async function worker() {
    while (cursor < total) {
      const fr = s.frames[cursor++];
      await new Promise((resolve) => {
        let settled = false;
        const finish = (ok, im) => {
          if (settled) return;
          settled = true;
          clearTimeout(timer);
          if (ok && im) { state.frameImgs.set(fr.name, im); loaded++; }
          done++;
          if (done % 8 === 0 || done === total) {
            setProgress(done / total);
            setStatus(`프레임 수신 중... ${done}/${total} (${Math.round((done / total) * 100)}%)`);
          }
          resolve();
        };
        const timer = setTimeout(() => finish(false, null), 10000);
        const im = new Image();
        im.onload = () => finish(true, im);
        im.onerror = () => finish(false, null);
        im.src = fr.url;
      });
    }
  }
  await Promise.all(Array.from({ length: workers }, () => worker()));
  setProgress(0);

  if (!loaded) {
    setStatus('프레임 디코딩 실패 (0/' + total + ')', true);
    return;
  }
  const lastIdx = Math.max(0, total - 1);
  state.frameIdx = lastIdx;
  scrub.value = lastIdx;
  state.camImage = state.frameImgs.get(s.frames[lastIdx].name)
    || state.frameImgs.get(s.frames[Math.floor(lastIdx / 2)].name)
    || state.camImage;
  const splitNote = s.is_split ? ' [좌측 카메라 자동복원]' : '';
  document.getElementById('camMetaText').textContent = `${total} frames${splitNote}`;
  state.v2Poses = null;
  state.v2Sig = '';
  state.v2Stats = null;
  switchTab('replay');
  if (state.synthAlgo === 'v2') {
    await refreshV2Poses(false);
  }
  rebuildSessionMosaic();
  const v2Info = (state.synthAlgo === 'v2' && state.v2Stats)
    ? ` | V2 폐루프 (${state.v2Stats.reg_keyframes}kf, ${state.v2Stats.mean_corr_cm}cm)`
    : '';
  setStatus(`세션 완료 (${loaded}/${total} 프레임, CAN ${s.records.length}건${s.rec_offset_ms != null ? ', +' + s.rec_offset_ms + 'ms' : ''}${v2Info})`);
}

async function loadSessionDir(dirPath) {
  try {
    setStatus(`세션 로딩 중: ${dirPath}...`);
    setProgress(0.1);
    const resp = await fetch('/api/load_session', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ dir: dirPath }),
    });
    const s = await resp.json();
    if (!resp.ok) { setProgress(0); setStatus(s.error || '세션 로드 실패', true); return; }
    await applyLoadedSessionPayload(s);
  } catch (err) {
    setProgress(0);
    setStatus('세션 로드 오류: ' + err, true);
  }
}

async function loadMp4SessionPair(pair) {
  try {
    setStatus('MP4 디코딩 & CAN 매칭 중 (서버 처리)...');
    setProgress(0.1);
    const resp = await fetch('/api/load_mp4_session', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(pair),
    });
    const s = await resp.json();
    if (!resp.ok) { setProgress(0); setStatus(s.error || 'MP4+CAN 페어 로드 실패', true); return; }
    await applyLoadedSessionPayload(s);
  } catch (err) {
    setProgress(0);
    setStatus('MP4+CAN 페어 오류: ' + err, true);
  }
}

async function submitManualPair() {
  try {
    const { mp4, tel, rep } = state.manualPair;
    if (!mp4 || !tel) { setStatus('.mp4 파일과 telemetry.csv 파일을 모두 선택하세요', true); return; }
    setStatus(`업로드 및 MP4+CAN 디코딩 중 (${mp4.name})...`);
    setProgress(0.1);
    const buf = await mp4.arrayBuffer();
    let bin = '';
    const bytes = new Uint8Array(buf);
    const chunk = 0x8000;
    for (let i = 0; i < bytes.length; i += chunk) {
      bin += String.fromCharCode.apply(null, bytes.subarray(i, i + chunk));
    }
    const mp4B64 = btoa(bin);
    const telText = await tel.text();
    const repText = rep ? await rep.text() : '';
    const resp = await fetch('/api/upload_mp4_pair', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ mp4_name: mp4.name, mp4_b64: mp4B64, tel_text: telText, report_text: repText }),
    });
    const s = await resp.json();
    if (!resp.ok) { setProgress(0); setStatus(s.error || 'MP4+CAN 업로드 실패', true); return; }
    togglePairModal(false);
    await applyLoadedSessionPayload(s);
  } catch (err) {
    setProgress(0);
    setStatus('MP4+CAN 업로드 오류: ' + err, true);
  }
}

async function loadSelectedScan() {
  try {
    const sel = document.getElementById('scanSelect');
    const val = sel.value;
    if (!val) { setStatus('목록에서 항목을 먼저 선택하세요', true); return; }
    if (val.startsWith('mp4pair::')) {
      await loadMp4SessionPair(JSON.parse(val.slice(9)));
    } else if (val.startsWith('session::')) {
      await loadSessionDir(val.slice(9));
    } else if (val.startsWith('image::')) {
      const path = val.slice(7);
      const resp = await fetch('/api/read_image?path=' + encodeURIComponent(path));
      const d = await resp.json();
      if (!resp.ok) { setStatus(d.error || '로드 실패', true); return; }
      state.validUMin = d.valid_u_min || 24;
      state.validUMax = d.valid_u_max || 1255;
      const im = new Image();
      im.onload = () => {
        state.camImage = im;
        document.getElementById('camMetaText').textContent = `${path} (${d.orig_w}x${d.orig_h} → 1280x720)`;
        renderAll();
        setStatus(`샘플 로드: ${path}`);
      };
      im.src = d.data_url;
    }
  } catch (err) {
    setProgress(0);
    setStatus('불러오기 오류: ' + err, true);
  }
}

function fitCanvasWraps() {
  const fitOne = (wrapSel, ratio) => {
    const wrap = document.querySelector(wrapSel);
    if (!wrap || !wrap.parentElement) return;
    const cw = wrap.parentElement.clientWidth;
    const ch = wrap.parentElement.clientHeight;
    if (cw <= 0 || ch <= 0) return;
    const w = Math.floor(Math.min(cw, ch * ratio));
    const h = Math.floor(Math.min(ch, cw / ratio));
    wrap.style.width = w + 'px';
    wrap.style.height = h + 'px';
  };
  fitOne('.cam-wrap', 16 / 9);
  fitOne('.bev-wrap', 8 / 9);
}

function switchTab(tab) {
  state.tab = tab;
  document.getElementById('tabSingle').classList.toggle('active', tab === 'single');
  document.getElementById('tabReplay').classList.toggle('active', tab === 'replay');
  document.getElementById('replayBar').classList.toggle('visible', tab === 'replay');
  if (tab === 'single' && state.playing) togglePlay();
  requestAnimationFrame(fitCanvasWraps);
  renderAll();
}

function togglePlay() {
  state.playing = !state.playing;
  document.getElementById('btnPlay').textContent = state.playing ? '❚❚ 일시정지' : '▶ 재생';
  if (state.playing && state.session) {
    state.playTimer = setInterval(() => {
      state.frameIdx = (state.frameIdx + 1) % state.session.frames.length;
      document.getElementById('frameScrub').value = state.frameIdx;
      rebuildSessionMosaic();
    }, 180);
  } else if (state.playTimer) {
    clearInterval(state.playTimer); state.playTimer = null;
  }
}

const HELPER_STEPS = [
  {
    id: 1,
    pill: '① 좌우·수평',
    title: '1단계: 가운데 정렬 & 기울기',
    goal: '<span class="wiz-swatch" style="background:#C084FC;"></span><b>보라 차폭선</b>과 <span class="wiz-swatch" style="background:#F8FAFC;"></span><b>중앙축</b>을 영상 속 빨강·노랑 세로선과 범퍼 중앙에 맞추세요.',
    autoMode: null,
    actions: [
      { label: '◀ 선을 왼쪽으로', key: 'yaw_deg', d: +0.5 },
      { label: '선을 오른쪽으로 ▶', key: 'yaw_deg', d: -0.5 },
      { label: '↺ 반시계 회전', key: 'roll_deg', d: -0.4 },
      { label: '시계 회전 ↻', key: 'roll_deg', d: +0.4 },
    ],
    sliders: [
      { key: 'yaw_deg', label: '좌우 틀어짐 (Yaw °)' },
      { key: 'roll_deg', label: '수평 기울기 (Roll °)' },
    ],
    note: '순정 빨강/노랑 세로선은 <b>차폭 기준</b>이므로 바닥 주차칸 흰선보다 안쪽에 위치하는 것이 정상입니다.',
  },
  {
    id: 2,
    pill: '② 빨강·노랑',
    title: '2단계: 빨간선(0.5m) · 노란선(1m) 맞추기',
    goal: '<span class="wiz-swatch" style="background:#FF5C7C;"></span><b>분홍선 → 영상 빨간선</b>, <span class="wiz-swatch" style="background:#FDE047;"></span><b>노란선 → 영상 중간 노란선</b>에 겹치게 하세요.',
    autoMode: 'pgs',
    autoLabel: '🎯 빨강·노랑선 4곳 찍고 자동 맞추기 (추천)',
    actions: [
      { label: '▲ 점선 위로 올리기', key: 'pitch_deg', d: +0.5 },
      { label: '▼ 점선 아래로 내리기', key: 'pitch_deg', d: -0.5 },
      { label: '↕ 빨강↔노랑 간격 넓히기', key: 'fy', d: +10 },
      { label: '↕ 간격 좁히기', key: 'fy', d: -10 },
    ],
    sliders: [
      { key: 'pitch_deg', label: '상하 각도 (Pitch °)' },
      { key: 'fy', label: '상하 배율 (FY)' },
    ],
    note: '직접 슬라이더를 찾기 어려우면 위 <b>4곳 클릭 자동 맞추기</b> 버튼을 눌러 영상의 모서리 4곳만 차례대로 클릭하세요.',
  },
  {
    id: 3,
    pill: '③ 바닥 11자',
    title: '3단계: 우측 BEV 바닥 주차선 11자(∥) 확인',
    goal: '우측 BEV에서 바닥 주차선이 <span class="wiz-swatch" style="background:#23E4C5;"></span><b>청록 점선</b>과 위아래 폭이 같은 <b>11자(∥)</b>면 정확합니다.',
    autoMode: 'stall',
    autoLabel: '🎯 바닥 주차선 4곳 찍고 자동 맞추기',
    actions: [
      { label: '╱╲ 아래 벌어짐 모으기', key: 'pitch_deg', d: +0.5 },
      { label: '╲╱ 아래 좁아짐 펴기', key: 'pitch_deg', d: -0.5 },
      { label: '⤢ 좌우 폭 넓히기', key: 'fx', d: +10 },
      { label: '⤡ 좌우 폭 좁히기', key: 'fx', d: -10 },
      { label: '( ) 바깥 휨 펴기', key: 'k1', d: -0.015 },
      { label: ') ( 안쪽 휨 펴기', key: 'k1', d: +0.015 },
    ],
    sliders: [
      { key: 'y_bay', label: '청록 기준선 좌우 이동 (m)' },
      { key: 'w_bay', label: '주차칸 기준폭 (W_bay m)' },
    ],
    note: '차가 한쪽으로 치우쳐 주차돼 있으면 <b>기준선 좌우 이동</b>으로 청록 점선만 살짝 옮겨 평행 여부를 확인하세요.',
  },
  {
    id: 4,
    pill: '④ 범퍼·저장',
    title: '4단계: 범퍼 컷 · 주행 이음새 · 저장',
    goal: '<span class="wiz-swatch" style="background:#FB923C;"></span><b>범퍼 컷</b>이 뒷범퍼를 깔끔히 자르는지 보고, 주행 리플레이 확인 후 JSON으로 저장하세요.',
    autoMode: null,
    actions: [
      { label: '▲ 범퍼 컷 올리기', key: 'bumper_v_edge', d: -6 },
      { label: '▼ 범퍼 컷 내리기', key: 'bumper_v_edge', d: +6 },
      { label: '▲ 상단 컷 올리기', key: 'min_v_px', d: -8 },
      { label: '▼ 상단 컷 내리기', key: 'min_v_px', d: +8 },
      { label: '조향 덜 꺾임 (비율↓)', key: 'default_steer_ratio', d: -0.3 },
      { label: '더 꺾임 (비율↑)', key: 'default_steer_ratio', d: +0.3 },
    ],
    sliders: [
      { key: 'default_steer_ratio', label: '핸들 조향비 (리플레이용)' },
      { key: 'camera_latency_ms', label: '영상-CAN 지연 (ms)' },
    ],
    note: '',
  },
];

function updateGuidedBanner() {
  const banner = document.getElementById('guidedPickBanner');
  const textEl = document.getElementById('guidedPickText');
  const camOv = document.getElementById('camOvCanvas');
  if (!banner || !textEl || !camOv) return;
  if (!state.guidedPick) {
    banner.classList.add('hidden');
    camOv.style.cursor = 'default';
    return;
  }
  const gp = state.guidedPick;
  const idx = gp.pts.length;
  const target = gp.targets[idx];
  if (!target) {
    textEl.textContent = '계산 중...';
    banner.classList.remove('hidden');
    camOv.style.cursor = 'wait';
    return;
  }
  textEl.textContent = `🎯 ${idx + 1}/4 클릭: ${target.prompt}`;
  banner.classList.remove('hidden');
  camOv.style.cursor = 'crosshair';
}

function startGuidedPick(mode) {
  const p = state.params;
  const dBump = Math.max(0, (p.rear_overhang_m || 0.855) + (p.cam_x || -0.866));
  const pgsHalf = 0.5 * ((p.width_mirrors_m || 1.94) + 0.24);
  const stallHalf = 0.5 * (p.w_bay || 2.50);
  if (state.tab !== 'single') switchTab('single');
  const targets = mode === 'stall'
    ? [
        { prompt: '가까운 바닥 흰선 [왼쪽 끝]을 클릭하세요', d_beh: 0.50 + dBump, y_veh: +stallHalf },
        { prompt: '가까운 바닥 흰선 [오른쪽 끝]을 클릭하세요', d_beh: 0.50 + dBump, y_veh: -stallHalf },
        { prompt: '중간 높이 바닥 흰선 [왼쪽]을 클릭하세요', d_beh: 1.00 + dBump, y_veh: +stallHalf },
        { prompt: '중간 높이 바닥 흰선 [오른쪽]을 클릭하세요', d_beh: 1.00 + dBump, y_veh: -stallHalf },
      ]
    : [
        { prompt: '영상 속 빨간 가로선 [왼쪽 끝]을 클릭하세요', d_beh: 0.50 + dBump, y_veh: +pgsHalf },
        { prompt: '영상 속 빨간 가로선 [오른쪽 끝]을 클릭하세요', d_beh: 0.50 + dBump, y_veh: -pgsHalf },
        { prompt: '영상 속 중간 노란선 [왼쪽 끝]을 클릭하세요', d_beh: 1.00 + dBump, y_veh: +pgsHalf },
        { prompt: '영상 속 중간 노란선 [오른쪽 끝]을 클릭하세요', d_beh: 1.00 + dBump, y_veh: -pgsHalf },
      ];
  state.guidedPick = { mode, targets, pts: [] };
  updateGuidedBanner();
  drawCameraOverlay();
}

function cancelGuidedPick() {
  state.guidedPick = null;
  updateGuidedBanner();
  drawCameraOverlay();
}

async function finishGuidedPick() {
  const gp = state.guidedPick;
  if (!gp || gp.pts.length < 4) return;
  const pts = gp.pts.slice();
  state.guidedPick = null;
  updateGuidedBanner();
  setStatus('4점 자동 보정 계산 중...');
  try {
    const resp = await fetch('/api/autofit', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        points: pts,
        params: state.params,
        free_keys: ['pitch_deg', 'yaw_deg', 'roll_deg', 'fx', 'fy'],
      }),
    });
    const data = await resp.json();
    if (!resp.ok) { setStatus('자동 보정 실패: ' + (data.error || resp.status), true); return; }
    pushUndo();
    Object.assign(state.params, data.params);
    state.pins = pts;
    renderPinList();
    syncControlsFromParams();
    renderAll();
    document.getElementById('hudRight').innerHTML =
      `W_bay: <strong>${(state.params.w_bay || 2.5).toFixed(2)}m</strong> | Auto-Fit RMSE: <strong>${data.rmse_px} px</strong>`;
    setStatus(`자동 보정 완료! (오차 ${data.rmse_px} px · ↩ 취소 가능)`);
  } catch (err) {
    setStatus('자동 보정 오류: ' + err, true);
  }
}

function renderHelperPanel() {
  const pillsHost = document.getElementById('wizStepPills');
  const cardHost = document.getElementById('wizCard');
  if (!pillsHost || !cardHost) return;
  const st = HELPER_STEPS.find((s) => s.id === state.helperStep) || HELPER_STEPS[1];

  pillsHost.innerHTML = '';
  for (const s of HELPER_STEPS) {
    const b = document.createElement('button');
    b.className = 'wiz-pill' + (s.id === st.id ? ' active' : '');
    b.textContent = s.pill;
    b.onclick = () => setHelperStep(s.id);
    pillsHost.appendChild(b);
  }

  const autoHtml = st.autoMode
    ? `<button class="wiz-auto-btn" onclick="startGuidedPick('${st.autoMode}')">${st.autoLabel}</button>`
    : '';
  const actsHtml = st.actions.map((a, idx) =>
    `<button class="wiz-act" data-act="${idx}">${a.label}</button>`
  ).join('');
  const slidersHtml = st.sliders.map((sl) => {
    const def = CONTROL_BY_KEY[sl.key];
    const val = Number(state.params[sl.key] ?? 0);
    return `
      <div class="ctrl">
        <span class="ctrl-lbl">${sl.label}</span>
        <span class="ctrl-val"><input type="number" id="wiz_num_${sl.key}" min="${def.min}" max="${def.max}" step="${def.step}" value="${val.toFixed(def.dec)}"></span>
        <input class="ctrl-rng" type="range" id="wiz_rng_${sl.key}" min="${def.min}" max="${def.max}" step="${def.step}" value="${Math.max(def.min, Math.min(def.max, val))}">
      </div>`;
  }).join('');

  let extraHtml = '';
  if (st.id === 3) {
    const spOn = document.getElementById('chkSplitCompare').checked ? 'checked' : '';
    extraHtml = `
      <label class="tog-row" style="font-size:12px; color:var(--text);">
        <span>순정 기본값 ↔ 현재값 반반 비교</span>
        <input type="checkbox" id="wizSplitChk" ${spOn}>
      </label>`;
  } else if (st.id === 4) {
    extraHtml = `
      <div style="display:flex; flex-direction:column; gap:6px;">
        <button class="btn btn-warn" style="width:100%;" onclick="switchTab(state.tab === 'replay' ? 'single' : 'replay')">
          ${state.tab === 'replay' ? '1. 광학 보정 탭으로 돌아가기' : '2. 주행 CAN 리플레이로 이음새 확인'}
        </button>
        <button class="btn btn-accent" style="width:100%; padding:9px; font-size:13px;" onclick="downloadOverride()">
          💾 cal_override.json 저장 (USB 적용)
        </button>
        <div style="display:grid; grid-template-columns:1fr 1fr 1fr; gap:5px;">
          <button class="btn btn-sm" onclick="saveLocalOverride()">로컬 저장</button>
          <button class="btn btn-sm" onclick="copyJavaParams()">Java 복사</button>
          <button class="btn btn-sm" onclick="document.getElementById('fileOvInput').click()">JSON 열기</button>
        </div>
      </div>`;
  }
  const noteHtml = st.note ? `<div class="wiz-note">${st.note}</div>` : '';

  cardHost.innerHTML = `
    <div class="wiz-title"><span>${st.title}</span><span class="pane-sub">${st.id}/4</span></div>
    <div class="wiz-goal">${st.goal}</div>
    ${autoHtml}
    <div class="wiz-act-grid">${actsHtml}</div>
    <div class="wiz-sliders">${slidersHtml}${extraHtml}</div>
    ${noteHtml}
    <div class="wiz-nav">
      <button class="btn btn-sm" onclick="setHelperStep(state.helperStep - 1)" ${st.id === 1 ? 'disabled' : ''}>◀ 이전 단계</button>
      <button class="btn btn-sm btn-accent" onclick="setHelperStep(state.helperStep + 1)" ${st.id === 4 ? 'disabled' : ''}>다음 단계 ▶</button>
    </div>
  `;

  cardHost.querySelectorAll('.wiz-act').forEach((btn) => {
    const a = st.actions[parseInt(btn.dataset.act, 10)];
    btn.addEventListener('click', () => nudgeParam(a.key, a.d));
  });
  st.sliders.forEach((sl) => {
    const def = CONTROL_BY_KEY[sl.key];
    const rng = document.getElementById('wiz_rng_' + sl.key);
    const num = document.getElementById('wiz_num_' + sl.key);
    const apply = (v, withUndo) => {
      if (!Number.isFinite(v)) return;
      if (withUndo) pushUndo();
      state.params[sl.key] = Math.max(def.min, Math.min(def.max, v));
      syncControlsFromParams();
      if (state.tab === 'replay' && state.session) scheduleReplayRebuild();
      else renderAll();
    };
    rng.addEventListener('pointerdown', () => pushUndo());
    rng.addEventListener('input', () => apply(parseFloat(rng.value), false));
    num.addEventListener('change', () => apply(parseFloat(num.value), true));
  });
  const wizSp = document.getElementById('wizSplitChk');
  if (wizSp) {
    wizSp.addEventListener('change', (e) => {
      document.getElementById('chkSplitCompare').checked = e.target.checked;
      document.getElementById('splitPosCtrl').classList.toggle('hidden', !e.target.checked);
      renderAll();
    });
  }
}

function setHelperStep(n) {
  state.helperStep = Math.max(1, Math.min(HELPER_STEPS.length, n));
  if (state.guidedPick) cancelGuidedPick();
  renderHelperPanel();
  renderAll();
}

// =========================================================================
// Idea 1: One-Click Video + CAN Auto-Calibration
// =========================================================================
const DIFF_LABELS = [
  ['pitch_deg', 'Pitch', 2, '°'],
  ['yaw_deg', 'Yaw', 2, '°'],
  ['roll_deg', 'Roll', 2, '°'],
  ['cam_z', '높이Z', 3, 'm'],
  ['cam_x', '위치X', 3, 'm'],
  ['k1', '왜곡K1', 3, ''],
  ['default_steer_ratio', '조향비', 2, ''],
  ['camera_latency_ms', '지연', 0, 'ms'],
  ['sas_offset_deg', '핸들영점', 2, '°'],
];

async function runAutoCalibrateSession() {
  if (!state.session || !state.session.session_id) {
    const selVal = document.getElementById('scanSelect').value || '';
    if (selVal.startsWith('mp4pair::') || selVal.startsWith('session::')) {
      await loadSelectedScan();
    }
  }
  if (!state.session || !state.session.session_id) {
    setStatus('먼저 상단에서 MP4+CAN 세션을 불러와주세요', true);
    return;
  }
  const btn = document.getElementById('btnAutoCalSession');
  const sumEl = document.getElementById('autoCalSummary');
  const origLabel = btn ? btn.textContent : '';
  if (btn) { btn.disabled = true; btn.textContent = '⏳ 자동 보정 계산 중... (약 2~4초)'; }
  setStatus('영상+CAN 다중 프레임 자동 보정 실행 중...');
  try {
    const before = Object.assign({}, state.params);
    const resp = await fetch('/api/auto_calibrate_session', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ session_id: state.session.session_id, params: state.params }),
    });
    const data = await resp.json();
    if (!resp.ok) {
      setStatus('자동 보정 실패: ' + (data.error || resp.status), true);
      return;
    }
    pushUndo();
    Object.assign(state.params, data.params);
    syncControlsFromParams();
    if (state.synthAlgo === 'v2' && state.session) await refreshV2Poses(true);
    if (state.tab !== 'replay') switchTab('replay');
    else rebuildSessionMosaic();

    const chips = [];
    for (const [k, name, dec, unit] of DIFF_LABELS) {
      const v0 = Number(before[k] ?? 0);
      const v1 = Number(data.params[k] ?? 0);
      const thr = dec === 0 ? 5 : (dec === 3 ? 0.002 : 0.03);
      if (Math.abs(v1 - v0) >= thr) {
        chips.push(`<span class="diff-chip">${name}: ${v0.toFixed(dec)}${unit} &rarr; ${v1.toFixed(dec)}${unit}</span>`);
      }
    }
    if (sumEl) {
      const pr = data.pairs || {};
      sumEl.innerHTML = `
        <div class="magic-summary-top">
          <span>&#9889; 오차 ${data.improvement_pct}% 감소 (${data.before_loss.toFixed(4)} &rarr; ${data.after_loss.toFixed(4)})</span>
          <span class="pane-sub">${data.elapsed_sec}s &middot; ${pr.total || 0}쌍</span>
        </div>
        <div style="font-size:11px; color:var(--muted);">R&harr;D ${pr.rd || 0}쌍 + 회전 ${pr.turn || 0}쌍 + 직진 ${pr.straight || 0}쌍 정합 완료 (&#8617; 취소 가능)</div>
        ${chips.length ? `<div class="diff-chips">${chips.join('')}</div>` : ''}
      `;
      sumEl.classList.remove('hidden');
    }
    setStatus(`원클릭 자동 보정 완료! (오차 ${data.improvement_pct}% 개선 · ${data.elapsed_sec}s)`);
  } catch (err) {
    setStatus('자동 보정 오류: ' + err, true);
  } finally {
    if (btn) { btn.disabled = false; btn.textContent = origLabel; }
  }
}

// =========================================================================
// Idea 2: Optometrist 2x2 Visual Comparison Tournament
// =========================================================================
function clampAbParam(key, val) {
  const def = CONTROL_BY_KEY[key];
  if (!def) return val;
  return Math.max(def.min, Math.min(def.max, val));
}

function makeAbDeltaCandidate(base, badge, desc, deltas) {
  const p = Object.assign({}, base);
  for (const [k, d] of Object.entries(deltas)) {
    p[k] = clampAbParam(k, Number(p[k] ?? 0) + d);
  }
  return { badge, desc, params: p };
}

const AB_ROUNDS = [
  {
    title: '바닥 거리 & 확대 비율 (높이/원근)',
    guide: '바닥 글자·타일이 가장 선명하고 차폭 대비 주차칸이 자연스러운 화면 1장을 클릭하세요.',
    build: (base, s) => [
      { badge: 'A · 현재 유지', desc: '기준값 그대로', params: Object.assign({}, base) },
      makeAbDeltaCandidate(base, 'B', `가깝게 확대 (높이 ${(-0.05 * s).toFixed(3)}m)`, { cam_z: -0.05 * s }),
      makeAbDeltaCandidate(base, 'C', `멀게 축소 (높이 +${(0.05 * s).toFixed(3)}m)`, { cam_z: +0.05 * s }),
      makeAbDeltaCandidate(base, 'D', `더 내려다보기 (Pitch +${(1.5 * s).toFixed(2)}°)`, { pitch_deg: +1.5 * s }),
    ],
  },
  {
    title: '주차선 11자 평행 (위/아래 벌어짐)',
    guide: '바닥 주차선이 청록 점선과 위아래 폭이 같은 11자(∥)에 가장 가까운 1장을 고르세요.',
    build: (base, s) => [
      { badge: 'A · 현재 유지', desc: '기준값 그대로', params: Object.assign({}, base) },
      makeAbDeltaCandidate(base, 'B', `위쪽 넓히기 (Pitch ${(-1.2 * s).toFixed(2)}°)`, { pitch_deg: -1.2 * s }),
      makeAbDeltaCandidate(base, 'C', `위쪽 좁히기 (Pitch +${(1.2 * s).toFixed(2)}°)`, { pitch_deg: +1.2 * s }),
      makeAbDeltaCandidate(base, 'D', `렌즈 앞쪽 보정 (X +${(0.06 * s).toFixed(3)}m)`, { cam_x: +0.06 * s }),
    ],
  },
  {
    title: '좌우 기울기 & 대칭 (틀어짐 교정)',
    guide: '주차선이 왼쪽이나 오른쪽으로 쏠리지 않고 수직 대칭인 화면 1장을 고르세요.',
    build: (base, s) => [
      { badge: 'A · 현재 유지', desc: '기준값 그대로', params: Object.assign({}, base) },
      makeAbDeltaCandidate(base, 'B', `왼쪽으로 회전 (Yaw ${(-0.9 * s).toFixed(2)}°)`, { yaw_deg: -0.9 * s }),
      makeAbDeltaCandidate(base, 'C', `오른쪽으로 회전 (Yaw +${(0.9 * s).toFixed(2)}°)`, { yaw_deg: +0.9 * s }),
      makeAbDeltaCandidate(base, 'D', `수평 기울기 (Roll +${(0.8 * s).toFixed(2)}°)`, { roll_deg: +0.8 * s }),
    ],
  },
  {
    title: '렌즈 휨 & 가로 폭 (배럴 왜곡)',
    guide: '주차선이 ( ) 바깥이나 ) ( 안쪽으로 휘지 않고 가장 곧게 뻗은 1장을 고르세요.',
    build: (base, s) => [
      { badge: 'A · 현재 유지', desc: '기준값 그대로', params: Object.assign({}, base) },
      makeAbDeltaCandidate(base, 'B', `휨 덜하게 (K1 ${(-0.025 * s).toFixed(3)})`, { k1: -0.025 * s }),
      makeAbDeltaCandidate(base, 'C', `휨 더 강하게 (K1 +${(0.025 * s).toFixed(3)})`, { k1: +0.025 * s }),
      makeAbDeltaCandidate(base, 'D', `좌우 폭 미세조정 (FX +${Math.round(16 * s)})`, { fx: +16 * s }),
    ],
  },
  {
    title: '회전 구간 이음새 (조향비 · 핸들 영점)',
    guide: '차가 꺾으며 들어갈 때 바닥 선이 겹쳐지지 않고 깔끔히 이어지는 1장을 고르세요.',
    build: (base, s, isSession) => isSession
      ? [
          { badge: 'A · 현재 유지', desc: '기준값 그대로', params: Object.assign({}, base) },
          makeAbDeltaCandidate(base, 'B', `회전 더 크게 (조향비 ${(-0.6 * s).toFixed(2)})`, { default_steer_ratio: -0.6 * s }),
          makeAbDeltaCandidate(base, 'C', `회전 덜 크게 (조향비 +${(0.6 * s).toFixed(2)})`, { default_steer_ratio: +0.6 * s }),
          makeAbDeltaCandidate(base, 'D', `핸들 영점 (SAS +${(0.8 * s).toFixed(2)}°)`, { sas_offset_deg: +0.8 * s }),
        ]
      : [
          { badge: 'A · 현재 유지', desc: '기준값 그대로', params: Object.assign({}, base) },
          makeAbDeltaCandidate(base, 'B', `상하 미세 (-0.5° Pitch)`, { pitch_deg: -0.5 * s }),
          makeAbDeltaCandidate(base, 'C', `상하 미세 (+0.5° Pitch)`, { pitch_deg: +0.5 * s }),
          makeAbDeltaCandidate(base, 'D', `수평 미세 (-0.5° Roll)`, { roll_deg: -0.5 * s }),
        ],
  },
  {
    title: '후진→전진(R→D) 타이밍 & 마무리',
    guide: '방향 전환 구간에서 바닥이 두 겹(고스트)으로 엇갈리지 않고 가장 선명한 1장을 고르세요.',
    build: (base, s, isSession) => isSession
      ? [
          { badge: 'A · 현재 유지', desc: '기준값 그대로', params: Object.assign({}, base) },
          makeAbDeltaCandidate(base, 'B', `영상 빠르게 (지연 ${Math.round(-60 * s)}ms)`, { camera_latency_ms: Math.round(-60 * s) }),
          makeAbDeltaCandidate(base, 'C', `영상 느리게 (지연 +${Math.round(60 * s)}ms)`, { camera_latency_ms: Math.round(+60 * s) }),
          makeAbDeltaCandidate(base, 'D', `많이 느리게 (지연 +${Math.round(120 * s)}ms)`, { camera_latency_ms: Math.round(+120 * s) }),
        ]
      : [
          { badge: 'A · 현재 유지', desc: '기준값 그대로', params: Object.assign({}, base) },
          makeAbDeltaCandidate(base, 'B', `좌우 미세 (-0.4° Yaw)`, { yaw_deg: -0.4 * s }),
          makeAbDeltaCandidate(base, 'C', `좌우 미세 (+0.4° Yaw)`, { yaw_deg: +0.4 * s }),
          makeAbDeltaCandidate(base, 'D', `높이 미세 (-0.02m Z)`, { cam_z: -0.02 * s }),
        ],
  },
];

function detectAbReversalFrame() {
  if (!state.session || !state.session.frames.length) return 0;
  integrateSessionOdometry();
  const n = state.poses.length;
  for (let i = 0; i < n; i++) {
    if (state.poses[i].revCount >= 1) {
      let best = Math.min(n - 1, i + 14);
      let bestSpd = -1;
      for (let k = Math.min(n - 1, i + 6); k <= Math.min(n - 1, i + 26); k++) {
        if (state.poses[k].speedKph > bestSpd) {
          bestSpd = state.poses[k].speedKph;
          best = k;
        }
      }
      return best;
    }
  }
  return n - 1;
}

function getAbTargetFrameIdx() {
  if (!state.session || !state.session.frames.length) return 0;
  const last = state.session.frames.length - 1;
  if (state.ab.viewMode === 'rd') return detectAbReversalFrame();
  if (state.ab.viewMode === 'end') return last;
  return Math.max(0, Math.min(last, state.frameIdx));
}

function syncAbViewPills() {
  const pills = document.getElementById('abVpPills');
  if (!pills) return;
  pills.classList.toggle('hidden', !state.session);
  document.getElementById('abVpRd').classList.toggle('active', state.ab.viewMode === 'rd');
  document.getElementById('abVpEnd').classList.toggle('active', state.ab.viewMode === 'end');
  document.getElementById('abVpCur').classList.toggle('active', state.ab.viewMode === 'cur');
}

function setAbViewpoint(mode) {
  state.ab.viewMode = mode;
  syncAbViewPills();
  renderAbRound();
}

function openAbTournament() {
  if (state.playing) togglePlay();
  if (state.guidedPick) cancelGuidedPick();
  const hasSess = !!(state.session && state.session.frames && state.session.frames.length);
  let hasRev = false;
  if (hasSess) {
    integrateSessionOdometry();
    hasRev = state.poses.some((p) => p.revCount >= 1);
  }
  state.ab = {
    open: true,
    roundIdx: 0,
    scale: 1.0,
    baseParams: Object.assign({}, state.params),
    history: [],
    candidates: [],
    viewMode: hasSess ? (hasRev ? 'rd' : 'end') : 'cur',
    viewFrameIdx: state.frameIdx,
  };
  document.getElementById('abOverlay').classList.remove('hidden');
  syncAbViewPills();
  renderAbRound();
}

function closeAbTournament(apply) {
  if (!state.ab.open) return;
  state.ab.open = false;
  document.getElementById('abOverlay').classList.add('hidden');
  if (apply && state.ab.baseParams) {
    pushUndo();
    Object.assign(state.params, state.ab.baseParams);
    syncControlsFromParams();
    setStatus('4장 비교 보정 결과를 적용했습니다! (↩ 취소 가능)');
  } else {
    setStatus('4장 비교 보정을 닫았습니다');
  }
  if (state.tab === 'replay' && state.session) {
    if (apply && state.synthAlgo === 'v2') refreshV2Poses(true);
    else rebuildSessionMosaic();
  } else {
    renderAll();
  }
}

function renderAbRound() {
  if (!state.ab.open) return;
  const rd = AB_ROUNDS[state.ab.roundIdx] || AB_ROUNDS[0];
  const hasSess = !!(state.session && state.session.frames && state.session.frames.length);
  const cands = rd.build(state.ab.baseParams, state.ab.scale, hasSess);
  state.ab.candidates = cands;

  const scaleTxt = state.ab.scale < 0.99 ? ` (미세 x${state.ab.scale})` : '';
  document.getElementById('abRoundBadge').textContent = `${state.ab.roundIdx + 1} / ${AB_ROUNDS.length}${scaleTxt}`;
  document.getElementById('abTitle').textContent = rd.title;
  document.getElementById('abGuide').textContent = rd.guide;
  document.getElementById('abBtnPrev').disabled = state.ab.history.length === 0;

  const glCanvas = document.getElementById('bevGlCanvas');
  const ovCanvas = document.getElementById('bevOvCanvas');
  const splitChk = document.getElementById('chkSplitCompare');
  const savedParams = state.params;
  const savedTab = state.tab;
  const savedFrame = state.frameIdx;
  const savedSplit = splitChk ? splitChk.checked : false;
  const targetFrame = hasSess ? getAbTargetFrameIdx() : savedFrame;

  try {
    if (splitChk) splitChk.checked = false;
    if (hasSess) {
      state.tab = 'replay';
      state.frameIdx = targetFrame;
    }
    cands.forEach((cand, idx) => {
      document.getElementById('abLbl' + idx).textContent = cand.badge;
      document.getElementById('abDesc' + idx).textContent = cand.desc;
      state.params = Object.assign({}, cand.params);
      if (hasSess) rebuildSessionMosaic();
      else renderAll();
      const dst = document.getElementById('abCanvas' + idx);
      const dctx = dst.getContext('2d');
      dctx.clearRect(0, 0, 640, 720);
      dctx.drawImage(glCanvas, 0, 0);
      dctx.drawImage(ovCanvas, 0, 0);
    });
  } finally {
    state.params = savedParams;
    state.tab = savedTab;
    state.frameIdx = savedFrame;
    if (splitChk) splitChk.checked = savedSplit;
    if (state.tab === 'replay' && state.session) rebuildSessionMosaic();
    else renderAll();
  }
}

function pickAbCandidate(idx) {
  if (!state.ab.open || !state.ab.candidates[idx]) return;
  state.ab.history.push({
    roundIdx: state.ab.roundIdx,
    scale: state.ab.scale,
    baseParams: Object.assign({}, state.ab.baseParams),
  });
  state.ab.baseParams = Object.assign({}, state.ab.candidates[idx].params);
  if (state.ab.roundIdx + 1 < AB_ROUNDS.length) {
    state.ab.roundIdx++;
    renderAbRound();
  } else {
    renderAbRound();
    document.getElementById('abGuide').textContent =
      '모든 6라운드 선택 완료! 상단 [✅ 이 결과 확정]을 누르거나 [🔄 더 미세하게]로 한 번 더 다듬으세요.';
  }
}

function prevAbRound() {
  if (!state.ab.open || !state.ab.history.length) return;
  const prev = state.ab.history.pop();
  state.ab.roundIdx = prev.roundIdx;
  state.ab.scale = prev.scale;
  state.ab.baseParams = prev.baseParams;
  renderAbRound();
}

function refineAbAgain() {
  if (!state.ab.open) return;
  state.ab.history.push({
    roundIdx: state.ab.roundIdx,
    scale: state.ab.scale,
    baseParams: Object.assign({}, state.ab.baseParams),
  });
  state.ab.scale = Math.max(0.2, +(state.ab.scale * 0.5).toFixed(2));
  state.ab.roundIdx = 0;
  renderAbRound();
}

// =========================================================================
// Method A: Direct Frame-Freeze Drag / Nudge Offset Calibration
// =========================================================================
function formatNudgeLatText(dyM) {
  const cm = dyM * 100.0;
  if (Math.abs(cm) < 0.05) return '0.0 cm';
  return cm > 0 ? `왼쪽 ${cm.toFixed(1)} cm` : `오른쪽 ${(-cm).toFixed(1)} cm`;
}

function updateNudgeReadout() {
  const n = state.nudge;
  const latEl = document.getElementById('nudgeLatVal');
  const lonEl = document.getElementById('nudgeLonVal');
  const rotEl = document.getElementById('nudgeRotVal');
  if (latEl) latEl.textContent = formatNudgeLatText(n.dy_m);
  if (lonEl) lonEl.textContent = `${(n.dx_m * 100).toFixed(1)}cm`;
  if (rotEl) rotEl.textContent = `${n.dtheta_deg.toFixed(1)}°`;
  const bevOv = document.getElementById('bevOvCanvas');
  if (bevOv) bevOv.style.cursor = n.active ? (n.dragging ? 'grabbing' : 'grab') : 'default';
}

function jumpToForwardFrame() {
  if (!state.session || !state.session.frames.length) return;
  integrateSessionOdometry();
  const n = state.poses.length;
  let best = -1, bestSpd = -1;
  for (let i = 0; i < n; i++) {
    const p = state.poses[i];
    if (p && p.gear === 5 && p.speedKph > bestSpd) {
      bestSpd = p.speedKph;
      best = i;
    }
  }
  if (best < 0) {
    for (let i = 0; i < n; i++) {
      if (state.poses[i] && state.poses[i].revCount >= 1) { best = Math.min(n - 1, i + 10); break; }
    }
  }
  if (best >= 0) {
    state.frameIdx = best;
    document.getElementById('frameScrub').value = best;
    rebuildSessionMosaic();
    setStatus(`전진(D) 시점 #${best + 1} 프레임으로 이동 — 바닥이 어긋난 만큼 좌우로 밀어보세요`);
  } else {
    setStatus('전진(D) 구간이 없어 현재 위치에서 조정합니다');
  }
}

async function toggleNudgeMode(forceState) {
  const next = (forceState !== undefined) ? !!forceState : !state.nudge.active;
  if (next && (!state.session || !state.session.session_id)) {
    const selVal = document.getElementById('scanSelect').value || '';
    if (selVal.startsWith('mp4pair::') || selVal.startsWith('session::')) {
      await loadSelectedScan();
    }
  }
  if (next && (!state.session || !state.session.session_id)) {
    setStatus('먼저 상단에서 MP4+CAN 세션을 불러와주세요', true);
    return;
  }
  if (state.playing && next) togglePlay();
  state.nudge.active = next;
  if (next) {
    state.nudge.dx_m = 0;
    state.nudge.dy_m = 0;
    state.nudge.dtheta_deg = 0;
    document.getElementById('nudgeResultText').classList.add('hidden');
    if (state.tab !== 'replay') switchTab('replay');
    const curPose = state.poses[state.frameIdx];
    const atD = curPose && curPose.gear === 5 && curPose.speedKph > 0.3;
    if (!atD) jumpToForwardFrame();
  }
  document.getElementById('nudgeBar').classList.toggle('hidden', !next);
  updateNudgeReadout();
  rebuildSessionMosaic();
  if (!next) setStatus('시점 좌우 맞추기를 닫았습니다');
}

function nudgeShift(ddx, ddy) {
  if (!state.nudge.active) return;
  state.nudge.dx_m = Math.max(-0.60, Math.min(0.60, +(state.nudge.dx_m + ddx).toFixed(4)));
  state.nudge.dy_m = Math.max(-0.60, Math.min(0.60, +(state.nudge.dy_m + ddy).toFixed(4)));
  updateNudgeReadout();
  renderAll();
}

function nudgeRotate(ddeg) {
  if (!state.nudge.active) return;
  state.nudge.dtheta_deg = Math.max(-15.0, Math.min(15.0, +(state.nudge.dtheta_deg + ddeg).toFixed(2)));
  updateNudgeReadout();
  renderAll();
}

function resetNudgeShift() {
  state.nudge.dx_m = 0;
  state.nudge.dy_m = 0;
  state.nudge.dtheta_deg = 0;
  updateNudgeReadout();
  renderAll();
}

async function applyNudgeOffset() {
  if (!state.nudge.active || !state.session || !state.session.session_id) return;
  const n = state.nudge;
  if (Math.abs(n.dx_m) + Math.abs(n.dy_m) + Math.abs(n.dtheta_deg) < 1e-4) {
    setStatus('먼저 좌우 버튼이나 드래그로 선을 맞춘 뒤 [보정값에 반영]을 누르세요', true);
    return;
  }
  const btn = document.getElementById('btnApplyNudge');
  const resEl = document.getElementById('nudgeResultText');
  const includeLatency = !!document.getElementById('chkNudgeIncLat').checked;
  if (btn) { btn.disabled = true; btn.textContent = '계산 중...'; }
  try {
    const before = Object.assign({}, state.params);
    const resp = await fetch('/api/solve_frame_offset', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        session_id: state.session.session_id,
        params: state.params,
        frame_idx: state.frameIdx,
        freeze_mode: n.freezeMode,
        dx_m: n.dx_m,
        dy_m: n.dy_m,
        dtheta_deg: n.dtheta_deg,
        include_latency: includeLatency,
      }),
    });
    const data = await resp.json();
    if (!resp.ok) {
      setStatus('오프셋 반영 실패: ' + (data.error || resp.status), true);
      return;
    }
    pushUndo();
    Object.assign(state.params, data.params);
    syncControlsFromParams();
    n.dx_m = 0; n.dy_m = 0; n.dtheta_deg = 0;
    updateNudgeReadout();
    if (state.synthAlgo === 'v2' && state.session) await refreshV2Poses(true);
    rebuildSessionMosaic();

    const diffs = [];
    for (const [k, lbl, dec, u] of [
      ['default_steer_ratio', '조향비', 2, ''],
      ['yaw_deg', 'Yaw', 2, '°'],
      ['cam_x', '위치X', 3, 'm'],
      ['roll_deg', 'Roll', 2, '°'],
      ['pitch_deg', 'Pitch', 2, '°'],
      ['cam_z', '높이Z', 3, 'm'],
      ['camera_latency_ms', '지연', 0, 'ms'],
    ]) {
      const v0 = Number(before[k] ?? 0), v1 = Number(data.params[k] ?? 0);
      const thr = dec === 0 ? 4 : (dec === 3 ? 0.002 : 0.02);
      if (Math.abs(v1 - v0) >= thr) diffs.push(`${lbl} ${v0.toFixed(dec)}${u}→${v1.toFixed(dec)}${u}`);
    }
    resEl.textContent =
      `반영 완료! (잔여 좌우 오차 ${data.lat_err_cm}cm · 기준 #${data.ref_idx + 1} · ${data.elapsed_ms}ms)`
      + (diffs.length ? ` | ${diffs.join(', ')}` : '');
    resEl.classList.remove('hidden');
    setStatus(`시점 오프셋 반영 완료 (좌우 잔여 ${data.lat_err_cm}cm · ↩ 취소 가능)`);
  } catch (err) {
    setStatus('오프셋 반영 오류: ' + err, true);
  } finally {
    if (btn) { btn.disabled = false; btn.textContent = '✅ 보정값에 반영'; }
  }
}

// =========================================================================
// Bootstrap
// =========================================================================
async function boot() {
  fitCanvasWraps();
  window.addEventListener('resize', fitCanvasWraps);
  if (typeof ResizeObserver !== 'undefined') {
    const ro = new ResizeObserver(() => fitCanvasWraps());
    document.querySelectorAll('.pane-body').forEach((el) => ro.observe(el));
  }
  buildSectionControls('extrinsics', 'secExtrinsics');
  buildSectionControls('intrinsics', 'secIntrinsics');
  buildSectionControls('mask', 'secMaskSliders');
  buildSectionControls('odom', 'secOdom');
  buildSectionControls('body', 'secBody');
  initGl();

  const [profResp, scanResp] = await Promise.all([fetch('/api/profiles'), fetch('/api/scan')]);
  state.profiles = await profResp.json();
  const scanData = await scanResp.json();

  const sel = document.getElementById('scanSelect');
  if (scanData.mp4_sessions && scanData.mp4_sessions.length) {
    const og = document.createElement('optgroup'); og.label = 'MP4 + CAN 자동 페어링 세션';
    scanData.mp4_sessions.forEach((p) => {
      const o = document.createElement('option');
      o.value = 'mp4pair::' + JSON.stringify({ mp4_path: p.mp4_path, session_dir: p.session_dir, rec_offset_ms: p.rec_offset_ms });
      o.textContent = p.label; og.appendChild(o);
    });
    sel.appendChild(og);
  }
  if (scanData.sessions.length) {
    const og = document.createElement('optgroup'); og.label = '실차 원본 프레임 + CAN 세션';
    scanData.sessions.forEach((s) => {
      const o = document.createElement('option'); o.value = 'session::' + s.dir; o.textContent = s.label; og.appendChild(o);
    });
    sel.appendChild(og);
  }
  if (scanData.images.length) {
    const og = document.createElement('optgroup'); og.label = '샘플 후방카메라 / 문서 이미지';
    scanData.images.forEach((im) => {
      const o = document.createElement('option'); o.value = 'image::' + im.path; o.textContent = im.label; og.appendChild(o);
    });
    sel.appendChild(og);
  }

  applyPreset('de22ev', false);

  document.getElementById('presetSelect').addEventListener('change', (e) => applyPreset(e.target.value, true));
  document.getElementById('fileImgInput').addEventListener('change', (e) => {
    if (e.target.files[0]) loadImageFromFile(e.target.files[0]);
  });
  document.getElementById('fileOvInput').addEventListener('change', async (e) => {
    const f = e.target.files[0]; if (!f) return;
    try {
      const obj = JSON.parse(await f.text());
      if (obj.profile_id && state.profiles[obj.profile_id] && obj.profile_id !== state.profileId) {
        applyPreset(obj.profile_id, true);
      }
      for (const k of Object.keys(obj)) {
        if (typeof obj[k] === 'number' && k in state.params) state.params[k] = obj[k];
      }
      syncControlsFromParams(); renderAll();
      setStatus(`가져오기 완료: ${f.name}`);
    } catch (err) { setStatus('JSON 파싱 오류: ' + err, true); }
  });
  ['chkPgsMask', 'chkLiveWedge'].forEach((id) =>
    document.getElementById(id).addEventListener('change', () => {
      if (state.tab === 'replay' && state.session) rebuildSessionMosaic();
      else renderAll();
    }));
  document.getElementById('chkHelperOverlay').addEventListener('change', () => renderAll());
  window.addEventListener('keydown', (e) => {
    const tag = (document.activeElement && document.activeElement.tagName) || '';
    if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
    if (state.ab && state.ab.open) {
      if (e.key === '1' || e.key === 'a' || e.key === 'A') pickAbCandidate(0);
      else if (e.key === '2' || e.key === 'b' || e.key === 'B') pickAbCandidate(1);
      else if (e.key === '3' || e.key === 'c' || e.key === 'C') pickAbCandidate(2);
      else if (e.key === '4' || e.key === 'd' || e.key === 'D') pickAbCandidate(3);
      else if (e.key === 'Backspace') { e.preventDefault(); prevAbRound(); }
      else if (e.key === 'Escape') closeAbTournament(false);
      return;
    }
    if (state.nudge && state.nudge.active) {
      const step = e.shiftKey ? 0.04 : 0.01;
      if (e.key === 'ArrowLeft') { e.preventDefault(); nudgeShift(0, +step); }
      else if (e.key === 'ArrowRight') { e.preventDefault(); nudgeShift(0, -step); }
      else if (e.key === 'ArrowUp') { e.preventDefault(); nudgeShift(+step, 0); }
      else if (e.key === 'ArrowDown') { e.preventDefault(); nudgeShift(-step, 0); }
      else if (e.key === 'Escape') { toggleNudgeMode(false); }
    }
  });
  document.getElementById('rngNudgeAlpha').addEventListener('input', (e) => {
    state.nudge.alpha = parseFloat(e.target.value) || 0.75;
    renderAll();
  });
  document.getElementById('selNudgeFreeze').addEventListener('change', (e) => {
    state.nudge.freezeMode = e.target.value || 'prev_gear';
    rebuildSessionMosaic();
  });
  document.getElementById('chkNudgeLockLat').addEventListener('change', (e) => {
    state.nudge.lockLateral = !!e.target.checked;
  });
  const bevOv = document.getElementById('bevOvCanvas');
  bevOv.addEventListener('pointerdown', (e) => {
    if (!state.nudge || !state.nudge.active) return;
    state.nudge.dragging = true;
    state.nudge.dragStartX = e.clientX;
    state.nudge.dragStartY = e.clientY;
    state.nudge.startDx = state.nudge.dx_m;
    state.nudge.startDy = state.nudge.dy_m;
    if (bevOv.setPointerCapture) {
      try { bevOv.setPointerCapture(e.pointerId); } catch (_) {}
    }
    updateNudgeReadout();
  });
  bevOv.addEventListener('pointermove', (e) => {
    if (!state.nudge || !state.nudge.active || !state.nudge.dragging) return;
    const rect = bevOv.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return;
    const dScreenX_m = ((e.clientX - state.nudge.dragStartX) / rect.width) * 8.0;
    state.nudge.dy_m = Math.max(-0.60, Math.min(0.60, +(state.nudge.startDy - dScreenX_m).toFixed(4)));
    if (!state.nudge.lockLateral || e.shiftKey) {
      const dScreenY_m = ((e.clientY - state.nudge.dragStartY) / rect.height) * 9.0;
      state.nudge.dx_m = Math.max(-0.60, Math.min(0.60, +(state.nudge.startDx - dScreenY_m).toFixed(4)));
    }
    updateNudgeReadout();
    renderAll();
  });
  const endBevDrag = () => {
    if (!state.nudge || !state.nudge.dragging) return;
    state.nudge.dragging = false;
    updateNudgeReadout();
  };
  bevOv.addEventListener('pointerup', endBevDrag);
  bevOv.addEventListener('pointercancel', endBevDrag);
  setUiMode(state.uiMode || 'simple');
  setHelperStep(state.helperStep || 2);
  updateUndoBtn();
  document.getElementById('chkSplitCompare').addEventListener('change', (e) => {
    document.getElementById('splitPosCtrl').classList.toggle('hidden', !e.target.checked);
    renderAll();
  });
  const spNum = document.getElementById('numSplitPos'), spRng = document.getElementById('rngSplitPos');
  spRng.addEventListener('input', () => { spNum.value = spRng.value; renderAll(); });
  spNum.addEventListener('change', () => { spRng.value = spNum.value; renderAll(); });

  document.getElementById('frameScrub').addEventListener('input', (e) => {
    state.frameIdx = parseInt(e.target.value, 10) || 0;
    rebuildSessionMosaic();
  });
  document.getElementById('videoScrub').addEventListener('change', (e) => {
    seekUploadedVideo(parseFloat(e.target.value) || 0);
  });
  document.getElementById('chkSplitCrop').addEventListener('change', () => {
    if (state.uploadVideo) seekUploadedVideo(parseFloat(document.getElementById('videoScrub').value) || 0);
  });
  document.getElementById('pairMp4Input').addEventListener('change', (e) => {
    state.manualPair.mp4 = e.target.files[0] || null;
    document.getElementById('pairMp4Name').textContent = state.manualPair.mp4 ? state.manualPair.mp4.name : '선택 안됨';
  });
  document.getElementById('pairTelInput').addEventListener('change', (e) => {
    state.manualPair.tel = e.target.files[0] || null;
    document.getElementById('pairTelName').textContent = state.manualPair.tel ? state.manualPair.tel.name : '선택 안됨';
  });
  document.getElementById('pairRepInput').addEventListener('change', (e) => {
    state.manualPair.rep = e.target.files[0] || null;
    document.getElementById('pairRepName').textContent = state.manualPair.rep ? state.manualPair.rep.name : '자동 +350ms';
  });

  // Click-to-Pin (or 4-Click Guided Auto-Calibration) on Left Camera Canvas
  const camOv = document.getElementById('camOvCanvas');
  camOv.addEventListener('click', (e) => {
    const rect = camOv.getBoundingClientRect();
    const u = ((e.clientX - rect.left) / rect.width) * 1280;
    const v = ((e.clientY - rect.top) / rect.height) * 720;
    if (state.guidedPick) {
      const gp = state.guidedPick;
      const tgt = gp.targets[gp.pts.length];
      if (!tgt) return;
      gp.pts.push({ u, v, d_beh: tgt.d_beh, y_veh: tgt.y_veh });
      updateGuidedBanner();
      drawCameraOverlay();
      if (gp.pts.length >= gp.targets.length) {
        finishGuidedPick();
      }
      return;
    }
    if (!document.getElementById('chkPinMode').checked && !e.shiftKey) return;
    const n = state.pins.length;
    const halfW = 0.5 * (state.params.w_bay || 2.50);
    const defD = [0.6, 0.6, 1.4, 1.4, 2.4, 2.4][n % 6];
    const defY = (n % 2 === 0) ? halfW : -halfW;
    state.pins.push({ u, v, d_beh: defD, y_veh: defY });
    renderPinList(); drawCameraOverlay();
  });

  if (scanData.sessions.length > 0 && '__AUTO_SEED_SESSION__' === '1') {
    await loadSessionDir(scanData.sessions[0].dir);
  } else if (scanData.images.length > 0 && '__AUTO_SEED_IMAGE__' === '1') {
    sel.value = 'image::' + scanData.images[0].path;
    await loadSelectedScan();
  }
}

boot().catch((e) => setStatus(String(e), true));
</script>
</body>
</html>
"""


class StudioHandler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt: str, *args: Any) -> None:
        return

    def _send_json(self, code: int, obj: Any) -> None:
        raw = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def _read_body(self, max_bytes: int = 128 * 1024 * 1024) -> bytes:
        cl = int(self.headers.get("Content-Length", "0"))
        if cl < 0 or cl > max_bytes:
            raise ValueError("Payload too large")
        return self.rfile.read(cl)

    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        qs = urllib.parse.parse_qs(parsed.query)

        if path == "/":
            html = HTML_STUDIO
            html = html.replace("'__AUTO_SEED_SESSION__'", "'1'" if CLI_SEED_SESSIONS else "'0'")
            html = html.replace("'__AUTO_SEED_IMAGE__'", "'1'" if CLI_SEED_IMAGES else "'0'")
            raw = html.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
            return

        if path == "/api/profiles":
            self._send_json(200, PROFILES)
            return

        if path == "/api/scan":
            self._send_json(200, scan_local_assets())
            return

        if path == "/api/read_image":
            img_path = (qs.get("path") or [""])[0]
            if not img_path or not os.path.isfile(img_path):
                self._send_json(404, {"error": "Image file not found"})
                return
            try:
                with open(img_path, "rb") as f:
                    raw = f.read()
                payload = decode_uploaded_image(raw, img_path)
                self._send_json(200, payload)
            except Exception as e:
                self._send_json(400, {"error": str(e)})
            return

        if path == "/api/upload_mp4_frame":
            vid = (qs.get("id") or [""])[0]
            t_sec = float((qs.get("t_sec") or ["0.0"])[0])
            split_crop = (qs.get("split_crop") or ["1"])[0] != "0"
            with CACHE_LOCK:
                entry = UPLOADED_MP4_CACHE.get(vid)
            if not entry:
                self._send_json(404, {"error": "Uploaded video expired"})
                return
            try:
                im, ow, oh, dur, actual_t = _decode_mp4_frame_at(entry["bytes"], t_sec)
                im_out, u_min, u_max, is_split = restore_vav_left_camera(im, auto_split_crop=split_crop)
                self._send_json(200, {
                    "data_url": _pil_to_jpeg_data_url(im_out),
                    "orig_w": ow,
                    "orig_h": oh,
                    "valid_u_min": u_min,
                    "valid_u_max": u_max,
                    "is_split": is_split,
                    "duration_sec": round(dur, 3),
                    "t_sec": round(actual_t, 3),
                })
            except Exception as e:
                self._send_json(400, {"error": str(e)})
            return

        if path == "/api/mp4_frame":
            cid = (qs.get("id") or [""])[0]
            try:
                idx = int((qs.get("idx") or ["-1"])[0])
            except ValueError:
                idx = -1
            with CACHE_LOCK:
                entry = MP4_SESSION_CACHE.get(cid)
                raw = entry["jpegs"][idx] if entry and 0 <= idx < len(entry["jpegs"]) else None
            if raw is None:
                self._send_json(404, {"error": "MP4 frame not found"})
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "max-age=3600")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
            return

        if path == "/api/session_frame":
            sdir = os.path.abspath((qs.get("dir") or [""])[0])
            name = (qs.get("name") or [""])[0]
            if not re.match(r"^f_[\w.-]+\.(jpg|jpeg|png)$", name, re.IGNORECASE):
                self._send_json(400, {"error": "Invalid frame filename"})
                return
            fpath = os.path.abspath(os.path.join(sdir, name))
            if not fpath.startswith(sdir) or not os.path.isfile(fpath):
                self._send_json(404, {"error": "Frame not found"})
                return
            with open(fpath, "rb") as f:
                raw = f.read()
            ctype = "image/png" if name.lower().endswith(".png") else "image/jpeg"
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "max-age=3600")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
            return

        self._send_json(404, {"error": "Not found"})

    def do_POST(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        qs = urllib.parse.parse_qs(parsed.query)

        if path == "/api/upload_image":
            try:
                name = (qs.get("name") or ["upload.jpg"])[0]
                t_sec = float(qs["t_sec"][0]) if "t_sec" in qs else None
                split_crop = (qs.get("split_crop") or ["1"])[0] != "0"
                raw = self._read_body()
                payload = decode_uploaded_image(raw, name, t_sec=t_sec, auto_split_crop=split_crop)
                self._send_json(200, payload)
            except Exception as e:
                self._send_json(400, {"error": str(e)})
            return

        if path == "/api/load_mp4_session":
            try:
                req = json.loads(self._read_body().decode("utf-8"))
                mp4_path = os.path.abspath(req["mp4_path"])
                sdir = os.path.abspath(req["session_dir"])
                tel_path = os.path.join(sdir, "telemetry.csv")
                if not os.path.isfile(mp4_path):
                    raise ValueError(f"MP4 not found: {mp4_path}")
                if not os.path.isfile(tel_path):
                    raise ValueError(f"telemetry.csv not found: {tel_path}")
                with open(tel_path, "r", encoding="utf-8", errors="replace") as tf:
                    tel_text = tf.read()
                rec_off = req.get("rec_offset_ms")
                rep_text = read_session_report(sdir)
                if rec_off is None:
                    rec_off = parse_report_rec_offset_ms(rep_text, os.path.basename(mp4_path))
                if rec_off is None:
                    rec_off = 350
                auto_split = req.get("auto_split_crop", True)
                payload = load_mp4_session_payload(
                    mp4_path, tel_text, int(rec_off),
                    label=f"{os.path.basename(mp4_path)} + {os.path.basename(sdir)}",
                    report_text=rep_text,
                    auto_split_crop=bool(auto_split),
                )
                self._send_json(200, payload)
            except Exception as e:
                self._send_json(400, {"error": str(e)})
            return

        if path == "/api/upload_mp4_pair":
            try:
                req = json.loads(self._read_body().decode("utf-8"))
                mp4_name = req.get("mp4_name") or "recording.mp4"
                mp4_bytes = base64.b64decode(req["mp4_b64"])
                tel_text = req["tel_text"]
                rep_text = req.get("report_text") or ""
                rec_off = req.get("rec_offset_ms")
                if rec_off is None and rep_text:
                    rec_off = parse_report_rec_offset_ms(rep_text, mp4_name)
                if rec_off is None:
                    rec_off = 350
                auto_split = req.get("auto_split_crop", True)
                payload = load_mp4_session_payload(
                    mp4_bytes, tel_text, int(rec_off),
                    label=mp4_name,
                    report_text=rep_text,
                    auto_split_crop=bool(auto_split),
                )
                self._send_json(200, payload)
            except Exception as e:
                self._send_json(400, {"error": str(e)})
            return

        if path == "/api/load_session":
            try:
                req = json.loads(self._read_body().decode("utf-8"))
                payload = load_session_payload(req["dir"])
                self._send_json(200, payload)
            except Exception as e:
                self._send_json(400, {"error": str(e)})
            return

        if path == "/api/autofit":
            try:
                req = json.loads(self._read_body().decode("utf-8"))
                res = auto_fit_calibration(req["points"], req["params"], req.get("free_keys", []))
                self._send_json(200, res)
            except Exception as e:
                self._send_json(400, {"error": str(e)})
            return

        if path == "/api/auto_calibrate_session":
            try:
                req = json.loads(self._read_body().decode("utf-8"))
                res = auto_calibrate_session(req["session_id"], req["params"])
                self._send_json(200, res)
            except Exception as e:
                self._send_json(400, {"error": str(e)})
            return

        if path == "/api/solve_frame_offset":
            try:
                req = json.loads(self._read_body().decode("utf-8"))
                res = solve_frame_offset(
                    req["session_id"],
                    req["params"],
                    int(req["frame_idx"]),
                    str(req.get("freeze_mode", "prev_gear")),
                    float(req.get("dx_m", 0.0)),
                    float(req.get("dy_m", 0.0)),
                    float(req.get("dtheta_deg", 0.0)),
                    bool(req.get("include_latency", False)),
                )
                self._send_json(200, res)
            except Exception as e:
                self._send_json(400, {"error": str(e)})
            return

        if path == "/api/compute_v2_poses":
            try:
                req = json.loads(self._read_body().decode("utf-8"))
                res = compute_v2_closed_loop_poses(req["session_id"], req["params"])
                self._send_json(200, res)
            except Exception as e:
                self._send_json(400, {"error": str(e)})
            return

        if path == "/api/save_local":
            try:
                req = json.loads(self._read_body().decode("utf-8"))
                os.makedirs(os.path.dirname(DEFAULT_SAVE_PATH), exist_ok=True)
                raw = (json.dumps(req, ensure_ascii=False, indent=2) + "\n").encode("utf-8")
                with open(DEFAULT_SAVE_PATH, "wb") as f:
                    f.write(raw)
                self._send_json(200, {"path": DEFAULT_SAVE_PATH, "bytes": len(raw)})
            except Exception as e:
                self._send_json(400, {"error": str(e)})
            return

        self._send_json(404, {"error": "Not found"})


class ReusableThreadingServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True
    request_queue_size = 128


def main() -> None:
    ap = argparse.ArgumentParser(description="HKG VAV PC Interactive WebGL2 Calibration Studio")
    ap.add_argument("--host", default="127.0.0.1", help="Bind address (default 127.0.0.1)")
    ap.add_argument("--port", type=int, default=8765, help="HTTP port (default 8765)")
    ap.add_argument("--no-browser", action="store_true", help="Do not auto-open web browser")
    ap.add_argument("--session", default="", help="Optional VAV session directory to pre-load")
    ap.add_argument("--image", default="", help="Optional camera frame (.jpg/.png/.bin/.mp4) to pre-load")
    ap.add_argument("--vav-root", default="", help="Optional VAV_PROBE root directory (contains recordings/ and session-*)")
    args = ap.parse_args()

    if args.session:
        CLI_SEED_SESSIONS.append(args.session)
    if args.image:
        CLI_SEED_IMAGES.append(args.image)
    if args.vav_root:
        CLI_SEED_VAV_ROOTS.append(args.vav_root)

    srv = ReusableThreadingServer((args.host, args.port), StudioHandler)
    url = f"http://{args.host}:{args.port}/"
    print(f"VAV Calibration Studio listening on {url}")
    if not args.no_browser:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping VAV Calibration Studio.")
        srv.shutdown()


if __name__ == "__main__":
    main()
