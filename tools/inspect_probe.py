#!/usr/bin/env python3
"""
PC inspector for vav-probe sessions pulled from USB:/VAV_PROBE/session-*.
- Prints probe_report.txt
- Summarizes frames.csv cadence and telemetry.csv signals
- Computes a quick Ackermann (x, y, heading) odometry preview
- Converts raw_0000.bin (if present) into viewable images under pc_preview/
  (supports RGBA8888 fmt=-1 as well as YUYV/UYVY/NV21/Y-plane)
"""

import csv
import math
import os
import sys


def clamp_u8(v: int) -> int:
    return 0 if v < 0 else 255 if v > 255 else v


def yuv_to_rgb(y: int, u: int, v: int):
    c = y - 16
    d = u - 128
    e = v - 128
    r = clamp_u8((298 * c + 409 * e + 128) >> 8)
    g = clamp_u8((298 * c - 100 * d - 208 * e + 128) >> 8)
    b = clamp_u8((298 * c + 516 * d + 128) >> 8)
    return r, g, b


def save_rgb_image(rgb_bytes: bytes, w: int, h: int, out_base: str):
    try:
        from PIL import Image
        img = Image.frombytes("RGB", (w, h), rgb_bytes)
        out_path = out_base + ".png"
        img.save(out_path)
        return out_path
    except Exception:
        out_path = out_base + ".ppm"
        with open(out_path, "wb") as f:
            f.write(f"P6\n{w} {h}\n255\n".encode("ascii"))
            f.write(rgb_bytes)
        return out_path


def decode_rgba8888(raw: bytes, w: int, h: int, flip_y: bool = False) -> bytes:
    need = w * h * 4
    if len(raw) < need:
        return b""
    out = bytearray(w * h * 3)
    for row in range(h):
        src_row = (h - 1 - row) if flip_y else row
        src_base = src_row * w * 4
        dst_base = row * w * 3
        for col in range(w):
            si = src_base + col * 4
            di = dst_base + col * 3
            out[di] = raw[si]
            out[di + 1] = raw[si + 1]
            out[di + 2] = raw[si + 2]
    return bytes(out)


def decode_yuyv_family(raw: bytes, w: int, h: int, order: str) -> bytes:
    out = bytearray(w * h * 3)
    need = w * h * 2
    if len(raw) < need:
        return b""
    oi = 0
    for i in range(0, need, 4):
        b0, b1, b2, b3 = raw[i], raw[i + 1], raw[i + 2], raw[i + 3]
        if order == "YUYV":
            y0, u, y1, v = b0, b1, b2, b3
        else:
            u, y0, v, y1 = b0, b1, b2, b3
        r0, g0, b_0 = yuv_to_rgb(y0, u, v)
        r1, g1, b_1 = yuv_to_rgb(y1, u, v)
        out[oi:oi + 3] = bytes((r0, g0, b_0))
        out[oi + 3:oi + 6] = bytes((r1, g1, b_1))
        oi += 6
    return bytes(out)


def decode_nv21(raw: bytes, w: int, h: int) -> bytes:
    need = (w * h * 3) // 2
    if len(raw) < need:
        return b""
    y_plane = raw[:w * h]
    vu_plane = raw[w * h:need]
    out = bytearray(w * h * 3)
    for row in range(h):
        uv_row = (row >> 1) * w
        y_row = row * w
        for col in range(w):
            y = y_plane[y_row + col]
            uv_idx = uv_row + (col & ~1)
            v = vu_plane[uv_idx]
            u = vu_plane[uv_idx + 1]
            r, g, b = yuv_to_rgb(y, u, v)
            p = (y_row + col) * 3
            out[p] = r
            out[p + 1] = g
            out[p + 2] = b
    return bytes(out)


def decode_y_gray(raw: bytes, w: int, h: int) -> bytes:
    if len(raw) < w * h:
        return b""
    out = bytearray(w * h * 3)
    for i in range(w * h):
        y = raw[i]
        p = i * 3
        out[p] = y
        out[p + 1] = y
        out[p + 2] = y
    return bytes(out)


def inspect_frames(session_dir: str):
    fcsv = os.path.join(session_dir, "frames.csv")
    if not os.path.isfile(fcsv):
        print("\n[frames.csv] missing")
        return 720, 480, 0

    rows = list(csv.DictReader(open(fcsv, "r", encoding="utf-8", errors="replace")))
    print(f"\n=== frames.csv ({len(rows)} saved frames) ===")
    if not rows:
        print("  STATUS: NO FRAMES CAPTURED")
        return 720, 480, 0

    w = int(rows[0]["width"])
    h = int(rows[0]["height"])
    fmt = int(rows[0]["format"])
    ts = [int(r["t_ms"]) for r in rows]
    dts = [ts[i] - ts[i - 1] for i in range(1, len(ts))]
    dur_s = max(1e-3, (ts[-1] - ts[0]) / 1000.0) if len(ts) > 1 else 0.0
    print(f"  STATUS: CAPTURED {len(rows)} frames ({w}x{h}, format={fmt})")
    print(f"  saved_types={set(r['saved_type'] for r in rows)}")
    if dts:
        print(f"  span={dur_s:.2f}s avg_fps={len(rows)/dur_s:.2f} dt_ms[min/avg/max]={min(dts)}/{sum(dts)/len(dts):.1f}/{max(dts)}")
    return w, h, fmt


def inspect_telemetry(session_dir: str):
    tcsv = os.path.join(session_dir, "telemetry.csv")
    if not os.path.isfile(tcsv):
        print("\n[telemetry.csv] missing")
        return

    rows = list(csv.DictReader(open(tcsv, "r", encoding="utf-8", errors="replace")))
    print(f"\n=== telemetry.csv ({len(rows)} rows) ===")
    if not rows:
        return

    gears = {}
    whls = []
    sas_vals = []
    pas_nz = 0
    x, y, yaw = 0.0, 0.0, 0.0
    last_whl_t = None
    wheelbase = 2.70
    steer_ratio = 14.5

    for r in rows:
        g = r.get("gear", "")
        if g:
            gears[g] = gears.get(g, 0) + 1
        fn = r.get("fn_hex", "")
        t_ms = int(r["t_ms"])
        if fn == "0x29" and r.get("whl_rl") and r.get("whl_rr"):
            v_kph = 0.5 * (float(r["whl_rl"]) + float(r["whl_rr"]))
            whls.append(v_kph)
            if last_whl_t is not None and t_ms > last_whl_t:
                dt = (t_ms - last_whl_t) / 1000.0
                if 0.0 < dt < 0.5:
                    sign = -1.0 if g == "7" else 1.0
                    v_ms = sign * (v_kph / 3.6)
                    sas_deg = float(r["sas_deg"]) if r.get("sas_deg") else 0.0
                    delta = math.radians(sas_deg / steer_ratio)
                    ds = v_ms * dt
                    x += ds * math.cos(yaw)
                    y += ds * math.sin(yaw)
                    yaw += (ds / wheelbase) * math.tan(delta)
            last_whl_t = t_ms
        elif fn == "0x46" and r.get("sas_deg"):
            sas_vals.append(float(r["sas_deg"]))
        elif fn == "0x3B" and r.get("pas11_hex"):
            if any(ch != "0" for ch in r["pas11_hex"]):
                pas_nz += 1

    print(f"  gear counts: {gears}")
    if whls:
        nz_whls = [v for v in whls if v > 0.01]
        print(f"  WHL_SPD11 samples={len(whls)} nonzero={len(nz_whls)} min_nz={min(nz_whls) if nz_whls else 0:.3f} max={max(whls):.3f} kph")
    if sas_vals:
        print(f"  SAS11 samples={len(sas_vals)} range=[{min(sas_vals):+.1f}, {max(sas_vals):+.1f}] deg")
    print(f"  PAS11 nonzero frames={pas_nz}")
    print(f"  Ackermann dead-reckoning est: end=({x:+.2f}m, {y:+.2f}m) heading={math.degrees(yaw):+.1f} deg")


def convert_raw_previews(session_dir: str, w: int, h: int, fmt: int):
    raw0 = os.path.join(session_dir, "frames", "raw_0000.bin")
    if not os.path.isfile(raw0):
        print("\n[raw_0000.bin] not present")
        return
    raw = open(raw0, "rb").read()
    nz = sum(1 for b in raw[:min(len(raw), 65536)] if b != 0)
    print(f"\n=== Converting raw_0000.bin ({len(raw)} bytes, fmt={fmt}, first64K nonzero={nz}) for {w}x{h} ===")
    out_dir = os.path.join(session_dir, "pc_preview")
    os.makedirs(out_dir, exist_ok=True)
    if fmt == -1:
        variants = [
            ("rgba", decode_rgba8888(raw, w, h, flip_y=False)),
            ("rgba_flipy", decode_rgba8888(raw, w, h, flip_y=True)),
        ]
    else:
        variants = [
            ("yuyv", decode_yuyv_family(raw, w, h, "YUYV")),
            ("uyvy", decode_yuyv_family(raw, w, h, "UYVY")),
            ("nv21", decode_nv21(raw, w, h)),
            ("y_gray", decode_y_gray(raw, w, h)),
        ]
    for name, rgb in variants:
        if rgb:
            p = save_rgb_image(rgb, w, h, os.path.join(out_dir, f"raw0_{name}"))
            print(f"  wrote {p}")


def main():
    if len(sys.argv) < 2:
        print("Usage: python tools/inspect_probe.py <session_dir>")
        sys.exit(2)
    session_dir = os.path.abspath(sys.argv[1])
    if not os.path.isdir(session_dir):
        print(f"Not a directory: {session_dir}")
        sys.exit(1)

    report = os.path.join(session_dir, "probe_report.txt")
    if os.path.isfile(report):
        print(open(report, "r", encoding="utf-8", errors="replace").read())
    else:
        print("[probe_report.txt] missing")

    print("\n=== Diagnostic Logs ===")
    for log_name in ("cam_logcat.txt", "root_cam_logcat.txt", "dmesg.txt"):
        lp = os.path.join(session_dir, log_name)
        if os.path.isfile(lp):
            print(f"  {log_name}: {os.path.getsize(lp)} bytes")
        else:
            print(f"  {log_name}: missing")

    w, h, fmt = inspect_frames(session_dir)
    inspect_telemetry(session_dir)
    convert_raw_previews(session_dir, w, h, fmt)


if __name__ == "__main__":
    main()
