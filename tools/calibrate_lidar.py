#!/usr/bin/env python3
"""Measure where the raw head LiDAR sits relative to the robot's floor frame. Read-only.

Run on the robot with ROS 2 sourced, the robot STANDING STILL, and Unitree's SLAM in
relocation mode (slam_tool.py reloc ...). It listens for a few seconds, aligns the raw
LiDAR scan to the SLAM points, and writes ~/.g1_autonomy/lidar_calibration.yaml, which
bringup.launch.py picks up automatically.

usage: python3 calibrate_lidar.py [--sensor-height 1.248] [--mode relocation|mapping]
"""
import argparse
import math
import os
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from g1_autonomy.calib_logic import align_raw_to_map, apply, voxel_subsample  # noqa: E402
from g1_autonomy.geometry import (invert_transform, matrix_to_rpy,  # noqa: E402
                                  quaternion_to_matrix, rpy_to_matrix)
from g1_autonomy.obstacle_logic import pointcloud2_to_xyz  # noqa: E402
from g1_autonomy.slam_adapter_logic import yaw_from_quaternion  # noqa: E402

FRAMES = 15


class Collector(Node):
    def __init__(self, mode, raw_topic):
        super().__init__("calibrate_lidar")
        self.raw, self.slam, self.odom = [], [], None
        self.raw_frame = self.slam_frame = None
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PointCloud2, raw_topic, self.on_raw, qos)
        self.create_subscription(PointCloud2, "/unitree/slam_%s/points" % mode, self.on_slam, qos)
        self.create_subscription(Odometry, "/unitree/slam_%s/odom" % mode, self.on_odom, qos)

    def on_raw(self, m):
        self.raw_frame = m.header.frame_id
        if len(self.raw) < FRAMES:
            self.raw.append(pointcloud2_to_xyz(m))

    def on_slam(self, m):
        self.slam_frame = m.header.frame_id
        if len(self.slam) < FRAMES:
            self.slam.append(pointcloud2_to_xyz(m))

    def on_odom(self, m):
        self.odom = m

    def done(self):
        return len(self.raw) >= FRAMES and len(self.slam) >= FRAMES and self.odom is not None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--sensor-height", type=float, default=1.248,
                    help="from: pcd_tool.py level <map>.pcd")
    ap.add_argument("--mode", default="relocation", choices=["relocation", "mapping"])
    ap.add_argument("--raw-topic", default="/utlidar/cloud_livox_mid360")
    ap.add_argument("--out", default=os.path.expanduser("~/.g1_autonomy/lidar_calibration.yaml"))
    a = ap.parse_args()

    rclpy.init()
    node = Collector(a.mode, a.raw_topic)
    print("listening (keep the robot still)...")
    t0 = time.time()
    while rclpy.ok() and not node.done() and time.time() - t0 < 20.0:
        rclpy.spin_once(node, timeout_sec=0.2)
    print("raw frames: %d (frame_id=%s) | SLAM frames: %d (frame_id=%s) | pose: %s"
          % (len(node.raw), node.raw_frame, len(node.slam), node.slam_frame,
             "yes" if node.odom else "NO"))
    if not node.done():
        sys.exit("Not enough data. Is lidar_driver on and SLAM in %s mode?" % a.mode)

    p, q = node.odom.pose.pose.position, node.odom.pose.pose.orientation
    t_map_body = np.eye(4)
    t_map_body[:3, :3] = quaternion_to_matrix(q.x, q.y, q.z, q.w)
    t_map_body[:3, 3] = [p.x, p.y, p.z]

    raw = np.concatenate(node.raw).astype(np.float64)
    rng = np.linalg.norm(raw, axis=1)
    raw = raw[(rng > 0.4) & (rng < 7.0)]
    slam = np.concatenate(node.slam).astype(np.float64)
    slam = slam[np.linalg.norm(slam - t_map_body[:3, 3], axis=1) < 7.0]
    print("points: raw %d, SLAM %d" % (len(raw), len(slam)))
    raw_s = voxel_subsample(raw, 0.04, 20000)
    slam_s = voxel_subsample(slam, 0.05, 3000)
    if len(slam_s) < 200:
        sys.exit("Too few SLAM points near the robot (%d)." % len(slam_s))

    print("aligning (about 10-30 s)...")
    t_map_lidar, res, runner = align_raw_to_map(raw_s, slam_s, t_map_body)

    # level floor frame under the robot at this moment (same definition as slam_adapter)
    yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
    t_map_base = np.eye(4)
    t_map_base[:3, :3] = rpy_to_matrix(0.0, 0.0, yaw)
    t_map_base[:3, 3] = [p.x, p.y, -a.sensor_height]
    t_base_lidar = invert_transform(t_map_base) @ t_map_lidar
    roll, pitch, yw = matrix_to_rpy(t_base_lidar[:3, :3])
    x, y, z = t_base_lidar[:3, 3]

    in_base = apply(t_base_lidar, raw_s)
    near = in_base[np.hypot(in_base[:, 0], in_base[:, 1]) < 4.0]
    floor_frac = float((np.abs(near[:, 2]) < 0.08).mean())
    below = float((near[:, 2] < -0.15).mean())
    rel = invert_transform(t_map_body) @ t_map_lidar
    rr, rp, ry = matrix_to_rpy(rel[:3, :3])

    print()
    print("alignment error (median)  : %.3f m   (next-best mounting: %.3f m)" % (res, runner))
    print("LiDAR vs SLAM body frame  : rpy %.1f %.1f %.1f deg, offset %.3f %.3f %.3f m"
          % (math.degrees(rr), math.degrees(rp), math.degrees(ry), *rel[:3, 3]))
    print("LiDAR in robot floor frame: xyz %.3f %.3f %.3f m, rpy %.1f %.1f %.1f deg"
          % (x, y, z, math.degrees(roll), math.degrees(pitch), math.degrees(yw)))
    print("check: %.0f%% of nearby points lie on the floor (z ~ 0), %.1f%% below it"
          % (100 * floor_frac, 100 * below))

    ok = res < 0.08 and runner > 1.5 * res and floor_frac > 0.05 and below < 0.03 \
        and 0.8 < z < 1.6
    if not ok:
        print("\nRESULT: NOT TRUSTED, nothing written. Paste this output.")
        sys.exit(1)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "w") as f:
        f.write("# written by calibrate_lidar.py; raw LiDAR pose in the level floor frame\n"
                "slam_adapter:\n  ros__parameters:\n    cloud_source: raw\n"
                "    raw_cloud_topic: %s\n"
                "    lidar_in_base_xyz: [%.4f, %.4f, %.4f]\n"
                "    lidar_in_base_rpy: [%.5f, %.5f, %.5f]\n"
                "    sensor_height: %.4f\n"
                % (a.raw_topic, x, y, z, roll, pitch, yw, a.sensor_height))
    print("\nRESULT: OK, written to", a.out)


if __name__ == "__main__":
    main()
