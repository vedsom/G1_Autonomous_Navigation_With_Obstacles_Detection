#!/usr/bin/env python3
"""Generate a synthetic indoor scene as a FAST-LIO-style PCD (frame = sensor frame at t0).

The scene is built in a level, floor-at-z=0 frame and then expressed in the sensor frame
using --height/--roll/--pitch, i.e. exactly what FAST-LIO would save if the robot started
upright on level ground with a tilted head-mounted LiDAR. Handy for testing the viewer and
for validating `pcd_tool.py level` (it should recover the same numbers).
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from g1_autonomy.geometry import invert_transform, make_transform  # noqa: E402
from g1_autonomy.pcd_io import PCD, write_pcd  # noqa: E402


def scene(rng, density=60.0):
    """Room 8 x 6 m, 2.6 m ceiling, a box, a pillar and a doorway-ish gap. Floor at z=0."""
    pts, inten = [], []

    def plane(x0, x1, y0, y1, z0, z1, i):
        area = max((x1 - x0) * (y1 - y0), (x1 - x0) * (z1 - z0), (y1 - y0) * (z1 - z0))
        n = int(area * density * 10)
        p = np.stack([rng.uniform(x0, x1, n), rng.uniform(y0, y1, n), rng.uniform(z0, z1, n)], 1)
        pts.append(p)
        inten.append(np.full(n, i) + rng.rand(n) * 10)

    plane(-1, 7, -3, 3, 0, 0, 40)            # floor
    plane(-1, 7, -3, 3, 2.6, 2.6, 20)        # ceiling
    plane(-1, -1, -3, 3, 0, 2.6, 80)         # back wall
    plane(7, 7, -3, 3, 0, 2.6, 80)           # front wall
    plane(-1, 7, -3, -3, 0, 2.6, 90)         # right wall
    plane(-1, 7, 3, 3, 0, 2.6, 90)           # left wall
    # box 0.6 x 0.6 x 0.5 at (3, 1)
    plane(2.7, 3.3, 0.7, 1.3, 0.5, 0.5, 150)
    for (xa, xb, ya, yb) in ((2.7, 2.7, 0.7, 1.3), (3.3, 3.3, 0.7, 1.3),
                             (2.7, 3.3, 0.7, 0.7), (2.7, 3.3, 1.3, 1.3)):
        plane(xa, xb, ya, yb, 0, 0.5, 150)
    # pillar 0.3 x 0.3 x 2.6 at (4.5, -1.2)
    for (xa, xb, ya, yb) in ((4.35, 4.35, -1.35, -1.05), (4.65, 4.65, -1.35, -1.05),
                             (4.35, 4.65, -1.35, -1.35), (4.35, 4.65, -1.05, -1.05)):
        plane(xa, xb, ya, yb, 0, 2.6, 200)
    return np.concatenate(pts), np.concatenate(inten)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--height", type=float, default=1.15, help="sensor height above floor (m)")
    ap.add_argument("--roll", type=float, default=0.03, help="rad")
    ap.add_argument("--pitch", type=float, default=0.35, help="rad (head-mount tilt)")
    ap.add_argument("--noise", type=float, default=0.01, help="range noise sigma (m)")
    ap.add_argument("--ascii", action="store_true")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()

    rng = np.random.RandomState(a.seed)
    base_pts, inten = scene(rng)
    base_pts += rng.randn(*base_pts.shape) * a.noise
    # sensor (body) pose in the level frame: at (0,0,height), rotated by roll/pitch
    t_ob = make_transform([0.0, 0.0, a.height], [a.roll, a.pitch, 0.0])
    t_bo = invert_transform(t_ob)
    homo = np.concatenate([base_pts, np.ones((len(base_pts), 1))], 1)
    body_pts = (homo @ t_bo.T)[:, :3]
    write_pcd(a.out, PCD(body_pts, inten), binary=not a.ascii)
    print("wrote %s: %d points (height=%.3f roll=%.3f pitch=%.3f)"
          % (a.out, len(body_pts), a.height, a.roll, a.pitch))


if __name__ == "__main__":
    main()
