"""Find where the raw LiDAR sits, by aligning a raw scan to SLAM points (numpy only).

The raw LiDAR cloud is in the sensor's own frame, whose orientation on the robot is not
documented reliably (it may be tilted or mounted upside down). Unitree's SLAM publishes
sparse points of the same scene in its map frame plus the pose of its body frame. Aligning
the two gives the raw-LiDAR pose without trusting any drawing.
"""
import itertools
import math

import numpy as np


def cube_rotations():
    """The 24 axis-aligned rotation matrices (all ways to mount a sensor square-on)."""
    out = []
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1.0, -1.0), repeat=3):
            r = np.zeros((3, 3))
            for row, (col, s) in enumerate(zip(perm, signs)):
                r[row, col] = s
            if np.linalg.det(r) > 0.5:
                out.append(r)
    return out


def nearest(src, tgt, chunk=400):
    """For each src point: index of and distance to the nearest tgt point (brute force)."""
    src = np.asarray(src, dtype=np.float32)
    tgt = np.asarray(tgt, dtype=np.float32)
    t2 = (tgt * tgt).sum(axis=1)
    idx = np.empty(len(src), dtype=np.int64)
    dist = np.empty(len(src), dtype=np.float32)
    for i in range(0, len(src), chunk):
        s = src[i:i + chunk]
        d2 = (s * s).sum(axis=1)[:, None] + t2[None, :] - 2.0 * (s @ tgt.T)
        j = d2.argmin(axis=1)
        idx[i:i + chunk] = j
        dist[i:i + chunk] = np.sqrt(np.maximum(d2[np.arange(len(s)), j], 0.0))
    return idx, dist


def kabsch(a, b):
    """Rigid R, t minimising |R a + t - b|."""
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    h = (a - ca).T @ (b - cb)
    u, _, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1.0, 1.0, d]) @ u.T
    return r, cb - r @ ca


def apply(t, xyz):
    return xyz @ t[:3, :3].T + t[:3, 3]


def residual(raw, map_pts, t):
    """Median distance from each SLAM point to the nearest transformed raw point."""
    _, d = nearest(map_pts, apply(t, raw))
    return float(np.median(d))


def icp(raw, map_pts, t0, iters=30):
    """Refine T (raw LiDAR frame -> map) so transformed raw points land on the SLAM points."""
    t = t0.copy()
    for _ in range(iters):
        q = apply(t, raw)
        idx, d = nearest(map_pts, q)
        thr = max(0.05, float(np.percentile(d, 60)))
        m = d <= thr
        if m.sum() < 30:
            break
        r, tr = kabsch(q[idx[m]], map_pts[m])
        delta = np.eye(4)
        delta[:3, :3], delta[:3, 3] = r, tr
        t = delta @ t
        if np.linalg.norm(tr) < 1e-4 and abs(math.acos(min(1.0, (np.trace(r) - 1) / 2))) < 1e-4:
            break
    return t, residual(raw, map_pts, t)


def align_raw_to_map(raw, map_pts, t_map_body, top=3):
    """Try every square-on mounting as a start, refine the best few, return the winner.

    Returns (T_map_lidar, residual_m, runner_up_residual_m).
    """
    starts = []
    for r in cube_rotations():
        t = t_map_body.copy()
        t[:3, :3] = t_map_body[:3, :3] @ r
        starts.append((residual(raw, map_pts, t), t))
    starts.sort(key=lambda x: x[0])
    refined = sorted((icp(raw, map_pts, t) for _, t in starts[:top]), key=lambda x: x[1])
    best_t, best_res = refined[0]
    runner = refined[1][1] if len(refined) > 1 else float("inf")
    return best_t, best_res, runner


def voxel_subsample(xyz, voxel, max_points, seed=0):
    key = np.unique(np.floor(xyz / voxel).astype(np.int64), axis=0, return_index=True)[1]
    xyz = xyz[key]
    if len(xyz) > max_points:
        xyz = xyz[np.random.RandomState(seed).choice(len(xyz), max_points, replace=False)]
    return xyz
