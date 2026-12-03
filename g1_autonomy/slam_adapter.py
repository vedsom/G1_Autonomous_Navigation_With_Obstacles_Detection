#!/usr/bin/env python3
"""Adapter between Unitree's built-in SLAM service and Nav2. Read-only towards the robot.

In:  Unitree SLAM pose  (nav_msgs/Odometry, frame "map" -> sensor), default relocation topic
     Unitree SLAM points (sensor_msgs/PointCloud2 in Unitree's map frame)
     Raw head LiDAR cloud (cloud_source = raw; needs tools/calibrate_lidar.py once)
Out: TF  map -> base_link   (base_link = level frame on the floor under the robot)
     /g1/odom               (same pose as Odometry)
     /g1/points_base        (nearby points in base_link, for the costmaps and obstacle_guard)

Obstacle points: Unitree's SLAM points are too sparse to trust for safety (a few hundred
per frame; a person or a chair can be missed), so with a calibration the raw LiDAR cloud
is used instead. The raw path does not depend on SLAM: it keeps working if SLAM is lost.

Our TF "map" has the same x/y as Unitree's map but z = 0 on the floor.

Everything is re-stamped with THIS computer's clock: the SLAM service runs on the robot's
internal computer, whose clock can differ from this one by days, which would break TF.
"""
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import TransformBroadcaster

from g1_autonomy.geometry import make_transform
from g1_autonomy.obstacle_logic import pointcloud2_to_xyz
from g1_autonomy.slam_adapter_logic import (crop_local, map_points_to_base,
                                            quaternion_from_yaw, yaw_from_quaternion)


class SlamAdapter(Node):
    def __init__(self):
        super().__init__("slam_adapter")
        self.declare_parameter("odom_topic", "/unitree/slam_relocation/odom")
        self.declare_parameter("cloud_topic", "/unitree/slam_relocation/points")
        self.declare_parameter("sensor_height", 1.248)   # from: pcd_tool.py level <map>.pcd
        self.declare_parameter("max_range", 8.0)
        self.declare_parameter("z_min", -0.5)
        self.declare_parameter("z_max", 2.5)
        self.declare_parameter("pose_timeout", 0.5)
        self.declare_parameter("cloud_source", "slam")    # "raw" or "slam"
        self.declare_parameter("raw_cloud_topic", "/utlidar/cloud_livox_mid360")
        self.declare_parameter("lidar_in_base_xyz", [0.0, 0.0, 1.248])
        self.declare_parameter("lidar_in_base_rpy", [0.0, 0.0, 0.0])
        self.declare_parameter("self_radius", 0.35)       # drop points on the robot itself

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.sensor_height = float(gp("sensor_height"))
        self.max_range = float(gp("max_range"))
        self.z_min, self.z_max = float(gp("z_min")), float(gp("z_max"))
        self.pose_timeout = float(gp("pose_timeout"))

        self._pose = None           # (x, y, yaw)
        self._pose_wall = None
        self._stamp = None          # stamp of the last TF we published
        self._warned_frame = False
        self._n_odom = 0
        self._n_cloud = 0
        self._n_pts = 0

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, gp("odom_topic"), self._on_odom, qos)
        self.source = gp("cloud_source")
        if self.source == "raw":
            t = make_transform(gp("lidar_in_base_xyz"), gp("lidar_in_base_rpy"))
            self._r_bl = t[:3, :3].astype(np.float32)
            self._t_bl = t[:3, 3].astype(np.float32)
            self.self_radius = float(gp("self_radius"))
            self.create_subscription(PointCloud2, gp("raw_cloud_topic"), self._on_raw, qos)
        elif self.source == "slam":
            self.create_subscription(PointCloud2, gp("cloud_topic"), self._on_cloud, qos)
            self.get_logger().warn("obstacle points come from the SPARSE SLAM cloud. Run "
                                   "tools/calibrate_lidar.py to use the raw LiDAR instead.")
        else:
            raise ValueError("cloud_source must be 'raw' or 'slam'")
        self._tf = TransformBroadcaster(self)
        self._odom_pub = self.create_publisher(Odometry, "/g1/odom", 10)
        self._cloud_pub = self.create_publisher(PointCloud2, "/g1/points_base", 5)
        self.create_timer(5.0, self._report)
        self.get_logger().info("slam_adapter up: pose <- %s, points <- %s (%s), sensor_height %.3f m"
                               % (gp("odom_topic"),
                                  gp("raw_cloud_topic") if self.source == "raw" else gp("cloud_topic"),
                                  self.source, self.sensor_height))

    def _on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self._pose = (p.x, p.y, yaw)
        self._pose_wall = time.monotonic()
        self._n_odom += 1
        stamp = self.get_clock().now().to_msg()
        self._stamp = stamp
        qx, qy, qz, qw = quaternion_from_yaw(yaw)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = "map"
        t.child_frame_id = "base_link"
        t.transform.translation.x = p.x
        t.transform.translation.y = p.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x, t.transform.rotation.y = qx, qy
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self._tf.sendTransform(t)

        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = "map"
        o.child_frame_id = "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = p.x, p.y
        o.pose.pose.orientation.x, o.pose.pose.orientation.y = qx, qy
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        self._odom_pub.publish(o)

    def _on_cloud(self, msg):
        if self._pose is None or time.monotonic() - self._pose_wall > self.pose_timeout:
            return   # no fresh pose: publish nothing, obstacle_guard then blocks translation
        if msg.header.frame_id not in ("map", "/map") and not self._warned_frame:
            self._warned_frame = True
            self.get_logger().warn("cloud frame_id is '%s', expected 'map': obstacle positions "
                                   "may be wrong" % msg.header.frame_id)
        try:
            xyz = pointcloud2_to_xyz(msg)
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.0)
            return
        x, y, yaw = self._pose
        base = crop_local(map_points_to_base(xyz, x, y, yaw, self.sensor_height),
                          self.max_range, self.z_min, self.z_max)
        self._publish_cloud(base, self._stamp)

    def _on_raw(self, msg):
        try:
            xyz = pointcloud2_to_xyz(msg)
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.0)
            return
        base = crop_local(xyz @ self._r_bl.T + self._t_bl, self.max_range, self.z_min, self.z_max)
        if base.shape[0]:
            base = base[base[:, 0] ** 2 + base[:, 1] ** 2 >= self.self_radius ** 2]
        # stamp with the latest pose's stamp when there is one, so TF lookups succeed;
        # without a pose the cloud is still published (the guard does not need SLAM)
        fresh = self._pose is not None and time.monotonic() - self._pose_wall <= self.pose_timeout
        self._publish_cloud(base, self._stamp if fresh else self.get_clock().now().to_msg())

    def _publish_cloud(self, base, stamp):
        self._n_cloud += 1
        self._n_pts += int(base.shape[0])

        out = PointCloud2()
        out.header.stamp = stamp
        out.header.frame_id = "base_link"
        out.height = 1
        out.width = int(base.shape[0])
        out.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate("xyz")]
        out.is_bigendian = False
        out.point_step = 12
        out.row_step = 12 * out.width
        out.is_dense = True
        out.data = np.ascontiguousarray(base, dtype="<f4").tobytes()
        self._cloud_pub.publish(out)

    def _report(self):
        self.get_logger().info("last 5 s: %d poses, %d clouds, ~%d points per cloud%s"
                               % (self._n_odom, self._n_cloud,
                                  self._n_pts // max(1, self._n_cloud),
                                  "" if self._n_odom else "  (no pose: is SLAM relocation running?)"))
        self._n_odom = self._n_cloud = self._n_pts = 0


def main(args=None):
    rclpy.init(args=args)
    node = SlamAdapter()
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
