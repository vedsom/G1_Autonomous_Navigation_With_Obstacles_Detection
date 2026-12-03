#!/usr/bin/env python3
"""Read-only check of the head RealSense depth camera. No ROS needed.

1. Lists RealSense devices.
2. Tries to open the depth stream (fails if another program already uses the camera).
3. Reads ~2 s of depth and reports how much of the image has valid depth.
4. Finds the floor in the depth points and reports the camera height and downward tilt.

usage: python3 depth_probe.py        (robot standing still, floor visible in front)
"""
import math
import sys
import time

import numpy as np

try:
    import pyrealsense2 as rs
except ImportError:
    sys.exit("pyrealsense2 is not installed for this python3")


def fit_floor(pts, iters=400, thresh=0.02, seed=0):
    """RANSAC plane whose normal is within 50 deg of the camera's 'up' (-y in camera frame)."""
    rng = np.random.RandomState(seed)
    up = np.array([0.0, -1.0, 0.0])
    best = (0, None, None)
    for _ in range(iters):
        a, b, c = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(b - a, c - a)
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn
        if n @ up < 0:
            n = -n
        if n @ up < math.cos(math.radians(50)):
            continue
        d = -n @ a
        if d < 0.2:                      # the camera must be above the plane
            continue
        inl = int((np.abs(pts @ n + d) < thresh).sum())
        if inl > best[0]:
            best = (inl, n, d)
    return best


def main():
    ctx = rs.context()
    devs = list(ctx.query_devices())
    if not devs:
        sys.exit("no RealSense device found")
    for d in devs:
        info = lambda k: d.get_info(k) if d.supports(k) else "?"  # noqa: E731
        print("device    : %s, serial %s, firmware %s, USB %s"
              % (info(rs.camera_info.name), info(rs.camera_info.serial_number),
                 info(rs.camera_info.firmware_version), info(rs.camera_info.usb_type_descriptor)))

    pipe, prof = rs.pipeline(), None
    for w, h, fps in ((640, 480, 15), (424, 240, 15), (480, 270, 15)):
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
        try:
            prof = pipe.start(cfg)
            print("stream    : depth %dx%d @ %d fps opened" % (w, h, fps))
            break
        except RuntimeError as exc:
            print("stream    : %dx%d failed: %s" % (w, h, exc))
    if prof is None:
        sys.exit("Could not open the depth stream. If it says busy, another program "
                 "(probably a Unitree video service) is using the camera.")

    scale = prof.get_device().first_depth_sensor().get_depth_scale()
    pc = rs.pointcloud()
    valid, pts_all, t0 = [], [], time.time()
    try:
        for _ in range(10):                       # let auto-exposure settle
            pipe.wait_for_frames(5000)
        while time.time() - t0 < 2.0:
            depth = pipe.wait_for_frames(5000).get_depth_frame()
            img = np.asanyarray(depth.get_data())
            valid.append(float((img > 0).mean()))
            v = np.asanyarray(pc.calculate(depth).get_vertices()).view(np.float32).reshape(-1, 3)
            v = v[(v[:, 2] > 0.2) & (v[:, 2] < 4.0)]
            if len(v):
                pts_all.append(v[::7])
    finally:
        pipe.stop()

    print("frames    : %d in 2 s, valid depth in %.0f%% of pixels (median)"
          % (len(valid), 100 * np.median(valid)))
    if not pts_all:
        sys.exit("no depth points between 0.2 and 4 m")
    pts = np.concatenate(pts_all).astype(np.float64)
    if len(pts) > 40000:
        pts = pts[np.random.RandomState(1).choice(len(pts), 40000, replace=False)]
    z = pts[:, 2]
    print("depth     : nearest %.2f m, median %.2f m, farthest %.2f m (depth scale %.4f m)"
          % (np.percentile(z, 1), np.median(z), np.percentile(z, 99), scale))

    inl, n, d = fit_floor(pts)
    if n is None:
        print("floor     : not found (is the floor in view?)")
        return
    # n = world 'up' seen from the camera; a nose-down camera sees it leaning backwards (-z)
    tilt = -math.degrees(math.asin(max(-1.0, min(1.0, float(n[2])))))
    roll = math.degrees(math.atan2(float(n[0]), -float(n[1])))
    print("floor     : %.0f%% of points; camera %.3f m above it, tilted %.1f deg down, roll %.1f deg"
          % (100.0 * inl / len(pts), d, tilt, roll))
    near = pts[np.abs(pts @ n + d) < 0.03]
    if len(near):
        # floor point closest to the camera, measured along the floor
        horiz = np.sqrt(np.maximum(np.sum(near ** 2, axis=1) - d * d, 0))
        print("floor seen: from %.2f m to %.2f m in front of the camera (along the floor)"
              % (np.percentile(horiz, 1), np.percentile(horiz, 99)))


if __name__ == "__main__":
    main()
