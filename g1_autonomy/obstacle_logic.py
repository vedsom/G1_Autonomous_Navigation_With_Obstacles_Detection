"""Pure-numpy logic for the last-resort obstacle guard (no ROS imports)."""
import math

import numpy as np

_PC2_DTYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def pointcloud2_to_xyz(msg):
    """sensor_msgs/PointCloud2 -> (N, 3) float32 array of finite points.

    Works on any ROS 2 distro (does not need sensor_msgs_py).
    """
    prefix = ">" if msg.is_bigendian else "<"
    names, formats, offsets = [], [], []
    for f in msg.fields:
        if f.name in ("x", "y", "z"):
            names.append(f.name)
            formats.append(prefix + _PC2_DTYPES[f.datatype])
            offsets.append(f.offset)
    if sorted(names) != ["x", "y", "z"]:
        raise ValueError("PointCloud2 has no x/y/z fields")
    dtype = np.dtype({"names": names, "formats": formats, "offsets": offsets,
                      "itemsize": msg.point_step})
    count = msg.width * msg.height
    arr = np.frombuffer(bytes(msg.data), dtype=dtype, count=count)
    xyz = np.stack([arr["x"], arr["y"], arr["z"]], axis=1).astype(np.float32)
    return xyz[np.isfinite(xyz).all(axis=1)]


def transform_points(xyz, r, t):
    """p' = R p + t for (N, 3) points."""
    return xyz @ np.asarray(r).T + np.asarray(t)


def crop_for_guard(xyz_base, max_range, z_min, z_max, min_range):
    """Keep points that can matter to the guard: inside the height band and range ring."""
    if xyz_base.shape[0] == 0:
        return xyz_base
    d2 = xyz_base[:, 0] ** 2 + xyz_base[:, 1] ** 2
    m = (xyz_base[:, 2] >= z_min) & (xyz_base[:, 2] <= z_max)
    m &= (d2 <= max_range ** 2) & (d2 >= min_range ** 2)
    return xyz_base[m]


def speed_scale(points, vx, vy, stop_dist, slow_dist, half_width):
    """Return a factor in [0, 1] to apply to the (vx, vy) command.

    `points` are (N, 3) in the robot base frame, already cropped to the height band.
    A corridor of width 2*half_width is swept in the direction of travel. The nearest
    point in it (distance measured from the base origin) sets the scale:
    0 at <= stop_dist, 1 at >= slow_dist, linear in between.
    """
    speed = math.hypot(vx, vy)
    if speed < 1e-3 or points.shape[0] == 0:
        return 1.0
    ux, uy = vx / speed, vy / speed
    along = points[:, 0] * ux + points[:, 1] * uy
    lateral = -points[:, 0] * uy + points[:, 1] * ux
    m = (along > 0.0) & (along <= slow_dist) & (np.abs(lateral) <= half_width)
    if not m.any():
        return 1.0
    nearest = float(along[m].min())
    if nearest <= stop_dist:
        return 0.0
    if nearest >= slow_dist:
        return 1.0
    return (nearest - stop_dist) / (slow_dist - stop_dist)


def nearest_in_corridor(points, vx, vy, max_dist, half_width, wz=0.0, min_radius=0.05):
    """Distance along the robot's upcoming path to the nearest point in the corridor, or None.

    The corridor follows the path the command will actually drive: a straight strip when the
    command does not turn, otherwise an arc of radius speed / wz. Without this, a robot curving
    past an obstacle stops for it because the obstacle sits in the straight strip (1 Dec test).
    `half_width` is measured across the path; the distance returned is the arc length.
    """
    speed = math.hypot(vx, vy)
    if speed < 1e-3 or points.shape[0] == 0:
        return None
    ux, uy = vx / speed, vy / speed
    xa = points[:, 0] * ux + points[:, 1] * uy          # along the direction of travel
    ya = -points[:, 0] * uy + points[:, 1] * ux         # to the left of it
    radius = speed / wz if abs(wz) > 1e-6 else float("inf")
    if abs(radius) > 50.0:                               # practically straight
        m = (xa > 0.0) & (xa <= max_dist) & (np.abs(ya) <= half_width)
        return float(xa[m].min()) if m.any() else None
    r = max(abs(radius), min_radius)
    side = 1.0 if radius > 0 else -1.0                   # +1 turning left, -1 right
    cy = side * r                                        # turn centre at (0, cy)
    lateral = np.abs(np.hypot(xa, ya - cy) - r)
    phi = np.arctan2(ya - cy, xa)                        # angle of each point about the centre
    phi0 = math.atan2(-cy, 0.0)                          # angle of the robot about the centre
    swept = np.mod(side * (phi - phi0), 2.0 * math.pi)   # angle travelled to reach it
    along = swept * r
    m = (along > 0.0) & (along <= max_dist) & (lateral <= half_width)
    return float(along[m].min()) if m.any() else None


def scale_from_distance(nearest, stop_dist, slow_dist):
    if nearest is None or nearest >= slow_dist:
        return 1.0
    if nearest <= stop_dist:
        return 0.0
    return (nearest - stop_dist) / (slow_dist - stop_dist)


def speed_margin(base, speed, reaction_time):
    """Distance that grows with speed: `base` at a standstill plus what is covered while the
    robot reacts and brakes (speed x reaction_time)."""
    return base + max(0.0, speed) * reaction_time


def keep_min_speed(scale, speed, min_speed):
    """Raise a partial slow-down so the result is at least `min_speed` (m/s).

    The G1 steps in place below about 0.1 m/s, so a smooth slow-down would leave it standing
    far before the stop distance. Full stops (scale 0) and full speed are left alone, and a
    command already slower than min_speed is never sped up.
    """
    if scale <= 0.0 or scale >= 1.0 or speed <= 1e-6 or speed < min_speed:
        return scale
    return max(scale, min_speed / speed)


class StopHold:
    """Keeps translation blocked for `hold` seconds after the last obstacle inside stop_dist.

    The head LiDAR does not reliably see things closer than roughly 0.8 m, so an obstacle
    that was inside the stop distance and then vanishes has most likely moved into that
    blind zone, not gone away.
    """

    def __init__(self, stop_dist, hold):
        self.stop_dist = stop_dist
        self.hold = hold
        self._until = None

    def update(self, nearest, now, stop_dist=None, hold=None):
        """Feed the current nearest distance (or None). Returns True while blocked.
        `stop_dist` / `hold` override the defaults for this call (closer when the depth
        camera covers the near zone)."""
        sd = self.stop_dist if stop_dist is None else stop_dist
        if nearest is not None and nearest <= sd:
            self._until = now + (self.hold if hold is None else hold)
        return self._until is not None and now < self._until
