#!/usr/bin/env python3
"""PCD utilities for FAST-LIO maps. Needs only numpy (matplotlib for `snapshot`, open3d for `view`).

  info       print point count, bounds, fields
  downsample voxel-grid downsample (makes big maps easy to view/share)
  level      find the floor, gravity-align + put floor at z=0, and print the sensor mount
             calibration (body_in_base xyz/rpy for bringup.launch.py)
  to2d       slice a cloud into a Nav2 occupancy map (.pgm + .yaml); for a Unitree SLAM map
             use --z-offset <sensor height> so x/y stay in the robot's map frame
  snapshot   headless PNG with top-down and side views (matplotlib)
  view       interactive 3D window (open3d). Or open tools/pcd_viewer.html in a browser.
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from g1_autonomy.geometry import level_rpy_from_normal, rpy_to_matrix  # noqa: E402
from g1_autonomy.pcd_io import PCD, read_pcd, write_pcd  # noqa: E402


# ------------------------------------------------------------------ core functions
def voxel_downsample(pcd, voxel):
    """One centroid per occupied voxel (intensity averaged too)."""
    q = np.floor(pcd.xyz / voxel).astype(np.int64)
    q -= q.min(axis=0)
    dims = q.max(axis=0) + 1
    key = (q[:, 0] * dims[1] + q[:, 1]) * dims[2] + q[:, 2]
    uniq, inv, counts = np.unique(key, return_inverse=True, return_counts=True)
    out = np.zeros((len(uniq), 3), dtype=np.float64)
    for ax in range(3):
        out[:, ax] = np.bincount(inv, weights=pcd.xyz[:, ax], minlength=len(uniq)) / counts
    inten = None
    if pcd.intensity is not None:
        inten = np.bincount(inv, weights=pcd.intensity, minlength=len(uniq)) / counts
    return PCD(out, inten, pcd.fields)


def fit_floor(xyz, max_tilt_deg=45.0, thresh=0.03, iters=800, seed=0, sensor_origin=(0, 0, 0)):
    """RANSAC the floor. Returns (normal_up, c, inlier_fraction) with plane n.p + c = 0.

    The floor is the near-horizontal plane that has the sensor origin ABOVE it
    (c > 0.2 m); that rejects the ceiling. Assumes the cloud's origin is the sensor pose at
    the start of the run (true for FAST-LIO PCDs), or pass sensor_origin explicitly.
    """
    rng = np.random.RandomState(seed)
    pts = xyz.astype(np.float64) - np.asarray(sensor_origin, dtype=np.float64)
    if len(pts) > 60000:
        pts = pts[rng.choice(len(pts), 60000, replace=False)]
    min_nz = math.cos(math.radians(max_tilt_deg))
    best = (0, None, None)
    for _ in range(iters):
        a, b, c3 = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(b - a, c3 - a)
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn
        if n[2] < 0:
            n = -n
        if n[2] < min_nz:
            continue
        c = -float(n @ a)
        if c < 0.2:
            continue
        inl = int((np.abs(pts @ n + c) < thresh).sum())
        if inl > best[0]:
            best = (inl, n, c)
    if best[1] is None:
        raise RuntimeError("no floor-like plane found (is the cloud's origin the sensor start pose?)")
    n, c = best[1], best[2]
    for _ in range(3):                                  # least-squares refinement
        m = np.abs(pts @ n + c) < thresh
        p = pts[m]
        centroid = p.mean(axis=0)
        _, _, vt = np.linalg.svd(p - centroid, full_matrices=False)
        n = vt[-1]
        if n[2] < 0:
            n = -n
        c = -float(n @ centroid)
    frac = float((np.abs(pts @ n + c) < thresh).mean())
    return n, c, frac


def level_cloud(pcd, **kw):
    """Rotate/translate so the floor is z=0 with +z up. Returns (new_pcd, info_dict)."""
    n, c, frac = fit_floor(pcd.xyz, **kw)
    roll, pitch = level_rpy_from_normal(n)
    r = rpy_to_matrix(roll, pitch, 0.0)
    out = pcd.xyz.astype(np.float64) @ r.T + np.array([0.0, 0.0, c])
    info = dict(normal=n, height=c, roll=roll, pitch=pitch, floor_fraction=frac)
    return PCD(out, pcd.intensity, pcd.fields), info


def occupancy_grid(pcd, resolution=0.05, z_min=0.15, z_max=1.6, ground_max=0.08,
                   z_offset=0.0, crop=0.0, min_hits=1):
    """Cloud -> (grid uint8, origin_xy). 0 occupied, 254 free, 205 unknown (Nav2 PGM).

    The cloud must have the floor at z = -z_offset (levelled cloud: 0; a Unitree SLAM map:
    -sensor height, so pass z_offset = sensor height). x/y are kept as they are, so the grid
    lines up with the map frame the robot localizes in. `crop` > 0 keeps points within that
    radius of the origin (drops strays seen through doors and windows). A cell is occupied
    only if at least `min_hits` points fall in it inside the obstacle band.
    """
    xyz = pcd.xyz.astype(np.float64)
    z = xyz[:, 2] + z_offset
    if crop > 0:
        keep = np.hypot(xyz[:, 0], xyz[:, 1]) <= crop
        xyz, z = xyz[keep], z[keep]
    lo = xyz[:, :2].min(axis=0) - 0.5
    hi = xyz[:, :2].max(axis=0) + 0.5
    w = int(math.ceil((hi[0] - lo[0]) / resolution))
    h = int(math.ceil((hi[1] - lo[1]) / resolution))
    ij = np.floor((xyz[:, :2] - lo) / resolution).astype(np.int64)
    ix, iy = ij[:, 0], ij[:, 1]
    grid = np.full((h, w), 205, dtype=np.uint8)
    ground = np.abs(z) <= ground_max
    grid[iy[ground], ix[ground]] = 254
    occ = (z >= z_min) & (z <= z_max)
    hits = np.bincount(iy[occ] * w + ix[occ], minlength=w * h).reshape(h, w)
    grid[hits >= max(1, min_hits)] = 0
    return grid[::-1], lo          # PGM row 0 is the top (max y)


def write_nav2_map(grid, origin, resolution, stem):
    h, w = grid.shape
    with open(stem + ".pgm", "wb") as f:
        f.write(b"P5\n%d %d\n255\n" % (w, h))
        f.write(grid.tobytes())
    with open(stem + ".yaml", "w") as f:
        f.write("image: %s\nmode: trinary\nresolution: %g\norigin: [%.3f, %.3f, 0.0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"
                % (os.path.basename(stem) + ".pgm", resolution, origin[0], origin[1]))


# ------------------------------------------------------------------ commands
def cmd_info(a):
    p = read_pcd(a.file)
    lo, hi = p.xyz.min(axis=0), p.xyz.max(axis=0)
    print("file       :", a.file)
    print("points     : %d" % len(p))
    print("fields     :", " ".join(p.fields))
    print("min xyz    : %.2f %.2f %.2f" % tuple(lo))
    print("max xyz    : %.2f %.2f %.2f" % tuple(hi))
    print("extent     : %.2f x %.2f x %.2f m" % tuple(hi - lo))
    print("centroid   : %.2f %.2f %.2f" % tuple(p.xyz.mean(axis=0)))
    if p.intensity is not None:
        print("intensity  : %.1f .. %.1f" % (p.intensity.min(), p.intensity.max()))


def cmd_downsample(a):
    p = read_pcd(a.file)
    q = voxel_downsample(p, a.voxel)
    write_pcd(a.out, q, binary=not a.ascii)
    print("%d -> %d points (voxel %.3f m) -> %s" % (len(p), len(q), a.voxel, a.out))


def cmd_level(a):
    p = read_pcd(a.file)
    q, i = level_cloud(p, max_tilt_deg=a.max_tilt)
    print("floor inliers      : %.1f%% of points" % (100 * i["floor_fraction"]))
    print("floor normal (sensor frame): %.4f %.4f %.4f" % tuple(i["normal"]))
    print("sensor height above floor  : %.3f m" % i["height"])
    print("sensor roll / pitch        : %.4f / %.4f rad  (%.2f / %.2f deg)"
          % (i["roll"], i["pitch"], math.degrees(i["roll"]), math.degrees(i["pitch"])))
    print()
    print("Suggested launch args (valid only if the robot started upright on level floor;")
    print("x and y offsets of the sensor from the base_link point on the floor are NOT")
    print("observable from the cloud, so measure those and edit):")
    print("  body_in_base_xyz:=0.0,0.0,%.3f body_in_base_rpy:=%.4f,%.4f,0.0"
          % (i["height"], i["roll"], i["pitch"]))
    if a.out:
        write_pcd(a.out, q, binary=True)
        print("levelled cloud written to", a.out)


def cmd_to2d(a):
    p = read_pcd(a.file)
    grid, origin = occupancy_grid(p, a.resolution, a.zmin, a.zmax, z_offset=a.z_offset,
                                  crop=a.crop, min_hits=a.min_hits)
    stem = os.path.splitext(a.out)[0]
    write_nav2_map(grid, origin, a.resolution, stem)
    n_occ, n_free = int((grid == 0).sum()), int((grid == 254).sum())
    print("%s.pgm / .yaml: %dx%d cells, occupied=%d free=%d unknown=%d"
          % (stem, grid.shape[1], grid.shape[0], n_occ, n_free, grid.size - n_occ - n_free))


def cmd_snapshot(a):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    p = read_pcd(a.file)
    if len(p) > a.max_points:
        p = p.subset(np.random.RandomState(0).choice(len(p), a.max_points, replace=False))
    x, y, z = p.xyz[:, 0], p.xyz[:, 1], p.xyz[:, 2]
    fig, ax = plt.subplots(1, 3, figsize=(18, 6))
    for axis, (u, v, t) in zip(ax, (("x", "y", "top (x-y)"), ("x", "z", "side (x-z)"),
                                    ("y", "z", "front (y-z)"))):
        du = {"x": x, "y": y, "z": z}
        sc = axis.scatter(du[u], du[v], c=z, s=0.3, cmap="turbo", linewidths=0)
        axis.set_xlabel(u + " [m]")
        axis.set_ylabel(v + " [m]")
        axis.set_title(t)
        axis.set_aspect("equal")
    fig.colorbar(sc, ax=ax, label="z [m]", shrink=0.8)
    fig.savefig(a.out, dpi=110, bbox_inches="tight")
    print("wrote", a.out)


def cmd_view(a):
    try:
        import open3d as o3d
    except ImportError:
        sys.exit("open3d is not installed (pip install open3d). "
                 "Alternative: open tools/pcd_viewer.html in a browser and drop the file in.")
    p = read_pcd(a.file)
    if a.voxel:
        p = voxel_downsample(p, a.voxel)
    z = p.xyz[:, 2]
    t = (z - z.min()) / max(1e-6, z.max() - z.min())
    colors = np.stack([t, 1 - np.abs(2 * t - 1), 1 - t], axis=1)
    pc = o3d.geometry.PointCloud()
    pc.points = o3d.utility.Vector3dVector(p.xyz.astype(np.float64))
    pc.colors = o3d.utility.Vector3dVector(colors)
    axes = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.5)
    o3d.visualization.draw_geometries([pc, axes], window_name=os.path.basename(a.file))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("info"); s.add_argument("file"); s.set_defaults(fn=cmd_info)

    s = sub.add_parser("downsample"); s.add_argument("file"); s.add_argument("out")
    s.add_argument("--voxel", type=float, default=0.05)
    s.add_argument("--ascii", action="store_true"); s.set_defaults(fn=cmd_downsample)

    s = sub.add_parser("level"); s.add_argument("file")
    s.add_argument("--out", help="write the levelled cloud here")
    s.add_argument("--max-tilt", type=float, default=45.0, help="deg, max floor tilt to accept")
    s.set_defaults(fn=cmd_level)

    s = sub.add_parser("to2d"); s.add_argument("file"); s.add_argument("out", help="stem or .pgm")
    s.add_argument("--resolution", type=float, default=0.05)
    s.add_argument("--zmin", type=float, default=0.15, help="obstacle band start above floor (m)")
    s.add_argument("--zmax", type=float, default=1.6, help="obstacle band end above floor (m)")
    s.add_argument("--z-offset", type=float, default=0.0,
                   help="added to z so the floor is at 0 (Unitree SLAM map: the sensor height, 1.248)")
    s.add_argument("--crop", type=float, default=0.0, help="keep points within this radius (m) of the origin")
    s.add_argument("--min-hits", type=int, default=1, help="points needed to mark a cell occupied")
    s.set_defaults(fn=cmd_to2d)

    s = sub.add_parser("snapshot"); s.add_argument("file"); s.add_argument("out")
    s.add_argument("--max-points", type=int, default=400000); s.set_defaults(fn=cmd_snapshot)

    s = sub.add_parser("view"); s.add_argument("file")
    s.add_argument("--voxel", type=float, default=0.0, help="downsample before viewing"); s.set_defaults(fn=cmd_view)

    a = ap.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
