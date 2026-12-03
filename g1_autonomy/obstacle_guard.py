#!/usr/bin/env python3
"""Last-resort obstacle guard: /cmd_vel -> /cmd_vel_guarded.

The corridor it checks follows the commanded path: straight, or curved when the command turns.

Two point sources are merged: the head LiDAR (required: stale LiDAR blocks translation) and,
when it is running, the head depth camera (/g1/depth_points_base), which sees the near zone
the LiDAR misses. Only while depth frames are arriving does the guard use the closer stop
distance (stop_dist_near) and the shorter hold; without them it falls back to stop_dist.

Nav2's costmaps are the primary obstacle avoidance. This node is an independent second
layer: it scales down (or zeroes) the translational command when a LiDAR point is inside a
corridor ahead, and it FAILS SAFE (zero translation) if the point cloud goes stale.
Rotation in place is passed through so the robot can turn away from an obstacle.

The cloud is expected in base_link (/g1/points_base from slam_adapter). `body_in_base_*`
can shift it if a different cloud source is used.
"""
import math
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

from g1_autonomy.geometry import make_transform
from g1_autonomy.obstacle_logic import (StopHold, crop_for_guard, keep_min_speed,
                                        nearest_in_corridor, speed_margin,
                                        pointcloud2_to_xyz, scale_from_distance,
                                        transform_points)


class ObstacleGuard(Node):
    def __init__(self):
        super().__init__("obstacle_guard")
        self.declare_parameter("cloud_topic", "/g1/points_base")
        self.declare_parameter("cmd_in", "/cmd_vel")
        self.declare_parameter("cmd_out", "/cmd_vel_guarded")
        self.declare_parameter("body_in_base_xyz", [0.0, 0.0, 0.0])
        self.declare_parameter("body_in_base_rpy", [0.0, 0.0, 0.0])
        self.declare_parameter("stop_dist", 1.0)
        self.declare_parameter("stop_hold", 8.0)   # s blocked after the last close obstacle
        self.declare_parameter("slow_dist", 1.8)
        self.declare_parameter("half_width", 0.40)
        self.declare_parameter("z_min", 0.12)     # base_link is on the floor
        self.declare_parameter("z_max", 1.50)
        self.declare_parameter("min_range", 0.25)  # ignore the robot's own body
        self.declare_parameter("cloud_window", 0.6)   # s of recent clouds merged together
        self.declare_parameter("cloud_timeout", 0.6)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("depth_topic", "/g1/depth_points_base")
        self.declare_parameter("depth_timeout", 0.5)
        self.declare_parameter("depth_window", 0.3)
        self.declare_parameter("depth_z_min", 0.06)    # the depth floor fit allows lower obstacles
        self.declare_parameter("stop_dist_near", 0.6)
        self.declare_parameter("stop_hold_near", 3.0)
        self.declare_parameter("min_move_speed", 0.12)   # slowest speed the G1 really walks
        self.declare_parameter("reaction_time", 0.8)     # s: stop and slow distances grow by speed x this
        self.declare_parameter("max_speed", 0.6)         # only sizes the point crop below

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        t_bb = make_transform(gp("body_in_base_xyz"), gp("body_in_base_rpy"))
        self.r_bb, self.t_bb = t_bb[:3, :3], t_bb[:3, 3]
        self.stop_dist = float(gp("stop_dist"))
        self.slow_dist = float(gp("slow_dist"))
        self.half_width = float(gp("half_width"))
        self.z_min, self.z_max = float(gp("z_min")), float(gp("z_max"))
        self.min_range = float(gp("min_range"))
        self.cloud_timeout = float(gp("cloud_timeout"))
        self.cloud_window = float(gp("cloud_window"))
        self._hold = StopHold(self.stop_dist, float(gp("stop_hold")))
        self._recent = deque()   # (time, points): the LiDAR scan pattern is sparse per frame,
        # so one frame can miss an obstacle the previous one saw. Use the union of a short window.
        self.cmd_timeout = float(gp("cmd_timeout"))
        self.depth_timeout = float(gp("depth_timeout"))
        self.depth_window = float(gp("depth_window"))
        self.depth_z_min = float(gp("depth_z_min"))
        self.stop_dist_near = float(gp("stop_dist_near"))
        self.stop_hold_near = float(gp("stop_hold_near"))
        self.min_move_speed = float(gp("min_move_speed"))
        self.reaction_time = float(gp("reaction_time"))
        self.crop_range = self.slow_dist + self.reaction_time * float(gp("max_speed")) + 0.5
        self._depth_recent = deque()
        self._depth_pts = np.zeros((0, 3), dtype=np.float32)
        self._depth_time = None
        self._depth_was_fresh = False

        self._pts = np.zeros((0, 3), dtype=np.float32)
        self._cloud_time = None
        self._cmd = (0.0, 0.0, 0.0)
        self._cmd_time = None

        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PointCloud2, gp("cloud_topic"), self._on_cloud, qos)
        self.create_subscription(PointCloud2, gp("depth_topic"), self._on_depth, qos)
        self.create_subscription(Twist, gp("cmd_in"), self._on_cmd, 10)
        self._pub = self.create_publisher(Twist, gp("cmd_out"), 10)
        self.create_timer(1.0 / float(gp("rate_hz")), self._tick)
        self.get_logger().info("obstacle_guard up")

    def _on_cloud(self, msg):
        try:
            xyz = pointcloud2_to_xyz(msg)
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.0)
            return
        base = transform_points(xyz, self.r_bb, self.t_bb)
        now = time.monotonic()
        self._recent.append((now, crop_for_guard(base, self.crop_range, self.z_min,
                                                 self.z_max, self.min_range)))
        while self._recent and now - self._recent[0][0] > self.cloud_window:
            self._recent.popleft()
        self._pts = np.concatenate([c for _, c in self._recent], axis=0)
        self._cloud_time = now

    def _on_depth(self, msg):
        try:
            xyz = pointcloud2_to_xyz(msg)          # already in base_link
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.0)
            return
        now = time.monotonic()
        self._depth_recent.append((now, crop_for_guard(xyz, self.crop_range,
                                                       self.depth_z_min, self.z_max,
                                                       self.min_range)))
        while self._depth_recent and now - self._depth_recent[0][0] > self.depth_window:
            self._depth_recent.popleft()
        self._depth_pts = np.concatenate([c for _, c in self._depth_recent], axis=0)
        self._depth_time = now

    def _on_cmd(self, msg):
        self._cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self._cmd_time = time.monotonic()

    def _tick(self):
        now = time.monotonic()
        out = Twist()
        if self._cmd_time is None or now - self._cmd_time > self.cmd_timeout:
            self._pub.publish(out)  # zero
            return
        vx, vy, wz = self._cmd
        moving = (vx * vx + vy * vy) > 1e-6
        scale = 1.0
        if moving:
            if self._cloud_time is None or now - self._cloud_time > self.cloud_timeout:
                scale = 0.0
                self.get_logger().warn("point cloud stale, blocking translation",
                                       throttle_duration_sec=2.0)
            else:
                depth_fresh = (self._depth_time is not None
                               and now - self._depth_time <= self.depth_timeout)
                if depth_fresh != self._depth_was_fresh:
                    self._depth_was_fresh = depth_fresh
                    self.get_logger().info(
                        "depth camera %s: stop distance %.2f m"
                        % ("active" if depth_fresh else "not available",
                           self.stop_dist_near if depth_fresh else self.stop_dist))
                pts = np.concatenate([self._pts, self._depth_pts]) if depth_fresh else self._pts
                speed = math.hypot(vx, vy)
                base = self.stop_dist_near if depth_fresh else self.stop_dist
                stop = speed_margin(base, speed, self.reaction_time)
                slow = speed_margin(self.slow_dist, speed, self.reaction_time)
                hold = self.stop_hold_near if depth_fresh else None
                nearest = nearest_in_corridor(pts, vx, vy, slow, self.half_width, wz=wz)
                scale = scale_from_distance(nearest, stop, slow)
                if self._hold.update(nearest, now, stop_dist=stop, hold=hold):
                    scale = 0.0
                    self.get_logger().info(
                        "STOP held (obstacle %s; stop distance %.2f m)"
                    % ("at %.2f m" % nearest if nearest is not None
                       else "was close, now out of view", stop),
                        throttle_duration_sec=1.0)
                elif scale < 1.0:
                    scale = keep_min_speed(scale, math.hypot(vx, vy), self.min_move_speed)
                    self.get_logger().info("obstacle at %.2f m, scale %.2f" % (nearest, scale),
                                           throttle_duration_sec=1.0)
        out.linear.x = vx * scale
        out.linear.y = vy * scale
        out.angular.z = wz
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
