"""Depth camera -> obstacle points in the robot's floor frame. numpy only (no ROS, no camera).

The head camera looks ~50 deg down and the head sways while walking, so a fixed mounting
angle would turn the floor into false obstacles. Instead the floor plane is fitted again in
every frame, and heights are measured from it. A fixed calibration is the fallback when the
floor is not visible (e.g. facing a wall up close).

Camera optical frame: x right, y down, z forward. Robot floor frame (base_link): x forward,
y left, z up, z = 0 on the floor.
"""
import math

import numpy as np


class Plane:
    """Floor as seen from the camera: unit normal `n` (pointing up) and height `d` (m)."""

    def __init__(self, n, d):
        self.n = np.asarray(n, dtype=np.float64) / np.linalg.norm(n)
        self.d = float(d)


def plane_from_mount(height, tilt_down_deg, roll_deg=0.0):
    """Floor plane implied by a fixed camera height and downward tilt (the fallback)."""
    t, r = math.radians(tilt_down_deg), math.radians(roll_deg)
    # world 'up' seen from a camera pitched down by t: leans back (-z) and up (-y)
    n = np.array([0.0, -math.cos(t), -math.sin(t)])
    # roll about the optical axis
    c, s = math.cos(r), math.sin(r)
    n = np.array([c * n[0] - s * n[1], s * n[0] + c * n[1], n[2]])
    return Plane(n, height)


def fit_floor(pts, prior, max_dev_deg=15.0, thresh=0.025, iters=120, min_frac=0.08,
              height_tol=0.2, rng=None):
    """RANSAC a floor plane close to `prior`. Returns (Plane or None, inlier fraction)."""
    if len(pts) < 50:
        return None, 0.0
    rng = rng or np.random.RandomState(0)
    cos_max = math.cos(math.radians(max_dev_deg))
    best_inl, best = 0, None
    for _ in range(iters):
        a, b, c = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(b - a, c - a)
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn
        if n @ prior.n < 0:
            n = -n
        if n @ prior.n < cos_max:
            continue
        d = -float(n @ a)
        if abs(d - prior.d) > height_tol:
            continue
        inl = int((np.abs(pts @ n + d) < thresh).sum())
        if inl > best_inl:
            best_inl, best = inl, (n, d)
    if best is None or best_inl < min_frac * len(pts):
        return None, best_inl / float(len(pts))
    n, d = best
    m = np.abs(pts @ n + d) < thresh                      # least-squares refinement
    p = pts[m]
    cen = p.mean(axis=0)
    _, _, vt = np.linalg.svd(p - cen, full_matrices=False)
    n2 = vt[-1]
    if n2 @ n < 0:
        n2 = -n2
    return Plane(n2, -float(n2 @ cen)), float(m.mean())


def to_base(pts, plane, cam_x=0.05, cam_y=0.0):
    """Camera points -> floor frame using the floor plane. Forward = optical axis on the floor."""
    n = plane.n
    z_axis = np.array([0.0, 0.0, 1.0])
    f = z_axis - (z_axis @ n) * n
    f /= np.linalg.norm(f)
    left = np.cross(n, f)
    out = np.empty((len(pts), 3), dtype=np.float32)
    out[:, 0] = pts @ f + cam_x
    out[:, 1] = pts @ left + cam_y
    out[:, 2] = pts @ n + plane.d
    return out


def obstacle_points(base, z_min=0.06, z_max=1.5, body_x=0.50, body_half_width=0.50,
                    max_range=2.5):
    """Keep points that are obstacles: above the floor band, below head height, not the
    robot's own legs/arms (a box in front of the body), within range."""
    if len(base) == 0:
        return base
    x, y, z = base[:, 0], base[:, 1], base[:, 2]
    m = (z >= z_min) & (z <= z_max) & (x <= max_range)
    m &= ~((x < body_x) & (np.abs(y) < body_half_width))
    return base[m]


class FloorTracker:
    """Keeps the floor plane frame to frame, falling back to the mounting calibration."""

    def __init__(self, fallback, max_age=10, **fit_kw):
        self.fallback = fallback
        self.plane = fallback
        self.age = 0              # frames since the last good fit
        self.max_age = max_age
        self.fit_kw = fit_kw
        self.last_frac = 0.0
        self.good = 0
        self.total = 0

    def update(self, pts, rng=None):
        self.total += 1
        prior = self.plane if self.age <= self.max_age else self.fallback
        plane, frac = fit_floor(pts, prior, rng=rng, **self.fit_kw)
        self.last_frac = frac
        if plane is not None:
            self.plane, self.age = plane, 0
            self.good += 1
        else:
            self.age += 1
            if self.age > self.max_age:
                self.plane = self.fallback
        return self.plane, plane is not None
