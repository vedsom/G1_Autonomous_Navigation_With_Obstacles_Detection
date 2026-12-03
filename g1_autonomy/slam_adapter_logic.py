"""Pure-numpy helpers for slam_adapter (no ROS imports, unit-testable)."""
import math

import numpy as np


def yaw_from_quaternion(qx, qy, qz, qw):
    """Heading of the body x-axis projected on the ground plane (valid for tilted sensors)."""
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def quaternion_from_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def map_points_to_base(xyz, x, y, yaw, sensor_height):
    """Points in Unitree's SLAM map frame -> level base frame on the floor under the robot.

    Unitree's map origin is the sensor position at the start of mapping, z up, so the floor
    is at z = -sensor_height there. The base frame has x forward, y left, z = 0 on the floor.
    """
    c, s = math.cos(yaw), math.sin(yaw)
    dx = xyz[:, 0] - x
    dy = xyz[:, 1] - y
    out = np.empty((xyz.shape[0], 3), dtype=np.float32)
    out[:, 0] = c * dx + s * dy
    out[:, 1] = -s * dx + c * dy
    out[:, 2] = xyz[:, 2] + sensor_height
    return out


def crop_local(xyz_base, max_range, z_min, z_max):
    """Keep points near the robot and in a sane height band (drops far strays)."""
    if xyz_base.shape[0] == 0:
        return xyz_base
    d2 = xyz_base[:, 0] ** 2 + xyz_base[:, 1] ** 2
    m = (d2 <= max_range * max_range) & (xyz_base[:, 2] >= z_min) & (xyz_base[:, 2] <= z_max)
    return xyz_base[m]
