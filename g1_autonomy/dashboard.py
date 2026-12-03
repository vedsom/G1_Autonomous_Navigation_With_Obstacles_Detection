#!/usr/bin/env python3
"""Demo dashboard node: serves a live 3D web view of the robot on http://<robot>:8080.

Shows the saved 3D map, the live LiDAR cloud, depth-camera obstacles, the robot with its
trail, the Nav2 path and goal, people / new objects (people_logic.py), and status
(localization, armed, navigation, safety guard). From the page you can click a goal on the
floor, cancel it, arm the bridge, and STOP (cancel navigation + disarm).

Only listens to our own topics and calls our own services / Nav2's action; changes nothing
on the robot itself.

    ros2 launch g1_autonomy dashboard.launch.py map_pcd:=/home/unitree/maps/<map>.pcd
"""
import math
import os
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import CompressedImage, PointCloud2
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from g1_autonomy.dashboard_web import DashboardState, floor_height, serve, voxel_downsample
from g1_autonomy.obstacle_logic import pointcloud2_to_xyz
from g1_autonomy.people_logic import StaticMask, Tracker, detect

NAV_STATES = {1: "accepted", 2: "active", 3: "cancelling", 4: "succeeded", 5: "cancelled",
              6: "aborted"}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Dashboard(Node):
    def __init__(self):
        super().__init__("dashboard")
        dp = self.declare_parameter
        dp("port", 8080)
        dp("map_pcd", "none")
        dp("map_pcd_floor", "auto")     # "auto" or a number: map z of the floor
        dp("map_pcd_voxel", 0.08)
        dp("map_pcd_max_points", 300000)
        dp("map_pcd_z_max", 2.3)        # hide the ceiling
        dp("cloud_voxel", 0.05)
        dp("cloud_max_points", 8000)
        dp("people", True)
        dp("allow_control", True)
        dp("camera_file", "/dev/shm/g1_camera.jpg")   # written by camera_sender
        gp = lambda n: self.get_parameter(n).value  # noqa: E731

        self.state = DashboardState()
        self.state.control = bool(gp("allow_control"))
        self.cloud_voxel, self.cloud_max = float(gp("cloud_voxel")), int(gp("cloud_max_points"))
        self.people_on = bool(gp("people"))
        self.tracker = Tracker()
        self.static = None
        self._clouds = []           # [(t, xyz_map)] last 0.3 s
        self._last_people = 0.0
        self._cmd_in = None         # (t, vx, wz)
        self._cmd_out = None
        self._pose = None

        sensor = qos_profile_sensor_data
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, "/g1/odom", self._on_odom, 20)
        self.create_subscription(PointCloud2, "/g1/points_base", self._on_lidar, sensor)
        self.create_subscription(PointCloud2, "/g1/depth_points_base", self._on_depth, sensor)
        self.create_subscription(Path, "/plan", self._on_plan, 5)
        self.create_subscription(CompressedImage, "/g1/camera/color/compressed",
                                 self._on_camera, sensor)
        self.create_subscription(OccupancyGrid, "/map", self._on_grid, latched)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_in, 10)
        self.create_subscription(Twist, "/cmd_vel_guarded", self._on_cmd_out, 10)
        self.create_subscription(Bool, "/cmd_vel_bridge/armed", self._on_armed, latched)
        self.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status",
                                 self._on_nav_status, 10)

        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.arm_cli = self.create_client(Trigger, "/cmd_vel_bridge/arm")
        self.disarm_cli = self.create_client(Trigger, "/cmd_vel_bridge/disarm")
        self.cancel_clis = [self.create_client(CancelGoal, n) for n in (
            "/navigate_to_pose/_action/cancel_goal", "/follow_path/_action/cancel_goal",
            "/compute_path_to_pose/_action/cancel_goal")]

        self.create_timer(0.05, self._do_requests)
        self.create_timer(0.2, self._update_guard)
        self.camera_file = str(gp("camera_file"))
        self._cam_mtime = 0.0
        self.create_timer(0.05, self._read_camera_file)

        if str(gp("map_pcd")).strip().lower() not in ("", "none"):
            threading.Thread(target=self._load_pcd, args=(os.path.expanduser(gp("map_pcd")),
                             gp("map_pcd_floor"), float(gp("map_pcd_voxel")),
                             int(gp("map_pcd_max_points")), float(gp("map_pcd_z_max"))),
                             daemon=True).start()
        html = os.path.join(get_package_share_directory("g1_autonomy"), "web", "dashboard.html")
        serve(self.state, html, port=int(gp("port")))
        self.get_logger().info("dashboard on http://<robot-ip>:%d  (control %s)"
                               % (gp("port"), "ON" if self.state.control else "off"))
        self.state.event("Dashboard started")

    # -- map --------------------------------------------------------------
    def _load_pcd(self, path, floor_param, voxel, max_points, z_max):
        try:
            from g1_autonomy.pcd_io import read_pcd
            t0 = time.time()
            xyz = read_pcd(path).xyz
            xyz = xyz[np.isfinite(xyz).all(axis=1)]
            floor = floor_height(xyz[:, 2]) if str(floor_param) == "auto" else float(floor_param)
            xyz = xyz.copy()
            xyz[:, 2] -= floor
            xyz = xyz[(xyz[:, 2] > -0.1) & (xyz[:, 2] < z_max)]
            xyz = voxel_downsample(xyz, voxel, max_points)
            self.state.set_map(xyz, round(floor, 3), path)
            self.get_logger().info("3D map %s: %d points shown, floor at map z %.3f (%.1f s)"
                                   % (path, len(xyz), floor, time.time() - t0))
        except Exception as e:  # noqa: BLE001
            self.get_logger().error("could not load map_pcd %s: %s" % (path, e))
            self.state.event("3D map not loaded: %s" % e)

    def _on_grid(self, msg):
        w, h, res = msg.info.width, msg.info.height, msg.info.resolution
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        data = np.asarray(msg.data, dtype=np.int16).reshape(h, w)
        r, c = np.nonzero(data >= 65)
        cells = np.stack([ox + (c + 0.5) * res, oy + (r + 0.5) * res], axis=1)
        self.state.set_grid(cells, res)
        self.static = StaticMask(msg.data, w, h, res, ox, oy)
        self.get_logger().info("2D map: %dx%d, %d occupied cells" % (w, h, len(cells)))

    # -- live data --------------------------------------------------------
    def _on_odom(self, msg):
        p = msg.pose.pose
        self._pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.state.set_pose(self._pose[0], self._pose[1], self._pose[2], time.time())

    def _to_map(self, xyz):
        x, y, yaw = self._pose
        c, s = math.cos(yaw), math.sin(yaw)
        out = np.empty_like(xyz)
        out[:, 0] = x + c * xyz[:, 0] - s * xyz[:, 1]
        out[:, 1] = y + s * xyz[:, 0] + c * xyz[:, 1]
        out[:, 2] = xyz[:, 2]
        return out

    def _on_lidar(self, msg):
        if self._pose is None:
            return
        now = time.time()
        pts = self._to_map(pointcloud2_to_xyz(msg))
        self._clouds = [(t, p) for t, p in self._clouds if now - t < 0.3] + [(now, pts)]
        merged = np.concatenate([p for _, p in self._clouds])
        view = merged[(merged[:, 2] > 0.08) & (merged[:, 2] < 2.0)]   # no floor / ceiling hits
        shown = voxel_downsample(view, self.cloud_voxel, self.cloud_max)
        with self.state.lock:
            self.state.lidar = shown
        if self.people_on and now - self._last_people > 0.2:
            self._last_people = now
            dets = detect(merged, self._pose[:2], self.static)
            self.state.set_people(self.tracker.update(dets, now))

    def _on_depth(self, msg):
        if self._pose is None:
            return
        pts = voxel_downsample(self._to_map(pointcloud2_to_xyz(msg)), 0.04, 4000)
        with self.state.lock:
            self.state.depth = pts
            self.state.depth_t = time.time()

    def _read_camera_file(self):
        try:
            mt = os.stat(self.camera_file).st_mtime
        except OSError:
            return
        if mt == self._cam_mtime:
            return
        self._cam_mtime = mt
        try:
            with open(self.camera_file, "rb") as f:
                jpg = f.read()
        except OSError:
            return
        if jpg[:2] == b"\xff\xd8":
            with self.state.lock:
                self.state.camera_jpg = jpg
                self.state.camera_t = time.time()

    def _on_camera(self, msg):
        with self.state.lock:
            self.state.camera_jpg = bytes(msg.data)
            self.state.camera_t = time.time()

    def _on_plan(self, msg):
        pts, last = [], None
        for ps in msg.poses:
            x, y = ps.pose.position.x, ps.pose.position.y
            if last is None or math.hypot(x - last[0], y - last[1]) > 0.08:
                pts.append((round(x, 3), round(y, 3)))
                last = (x, y)
        if msg.poses:
            e = msg.poses[-1].pose.position
            pts.append((round(e.x, 3), round(e.y, 3)))
        with self.state.lock:
            self.state.plan = pts
            if pts and self.state.nav["state"] in ("active", "accepted"):
                self.state.goal = pts[-1]

    def _on_nav_status(self, msg):
        if not msg.status_list:
            return
        last = max(msg.status_list, key=lambda s: (s.goal_info.stamp.sec,
                                                     s.goal_info.stamp.nanosec))
        self.state.set_nav(NAV_STATES.get(last.status, "status %d" % last.status))
        if last.status in (4, 5, 6):
            with self.state.lock:
                self.state.plan = []

    def _on_cmd_in(self, msg):
        self._cmd_in = (time.time(), msg.linear.x, msg.angular.z)

    def _on_cmd_out(self, msg):
        self._cmd_out = (time.time(), msg.linear.x, msg.angular.z)

    def _on_armed(self, msg):
        self.state.set_armed(bool(msg.data))

    def _update_guard(self):
        now = time.time()
        if self._cmd_in is None or now - self._cmd_in[0] > 0.6:
            return self.state.set_guard("idle", 1.0)
        vin = abs(self._cmd_in[1])
        vout = abs(self._cmd_out[1]) if self._cmd_out and now - self._cmd_out[0] < 0.6 else 0.0
        if vin < 0.02:
            self.state.set_guard("clear", 1.0)
        elif vout < 0.01:
            self.state.set_guard("stop", 0.0)
        elif vout < 0.95 * vin:
            self.state.set_guard("slowing", vout / vin)
        else:
            self.state.set_guard("clear", 1.0)

    # -- requests from the page -------------------------------------------
    def _do_requests(self):
        while not self.state.requests.empty():
            name, body = self.state.requests.get_nowait()
            try:
                getattr(self, "_req_" + name)(body)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error("request %s failed: %s" % (name, e))
                self.state.event("%s failed: %s" % (name, e))

    def _req_goal(self, body):
        if not self.nav.server_is_ready():
            self.state.event("Goal not sent: Nav2 is not running")
            return
        gx, gy = body["x"], body["y"]
        yaw = math.atan2(gy - self._pose[1], gx - self._pose[0]) if self._pose else 0.0
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = "map"
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = gx, gy
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        with self.state.lock:
            self.state.goal = (round(gx, 3), round(gy, 3))
        self.nav.send_goal_async(g)
        self.state.event("Goal sent: x %.2f  y %.2f" % (gx, gy))

    def _cancel_all(self):
        for cli in self.cancel_clis:
            if cli.service_is_ready():
                cli.call_async(CancelGoal.Request())

    def _req_cancel(self, _body):
        self._cancel_all()
        self.state.event("Goal cancelled")

    def _req_stop(self, _body):
        self._cancel_all()
        if self.disarm_cli.service_is_ready():
            self.disarm_cli.call_async(Trigger.Request())
        self.state.event("STOP pressed: navigation cancelled, robot disarmed")

    def _req_arm(self, _body):
        if not self.arm_cli.service_is_ready():
            self.state.event("Arm failed: cmd_vel_bridge not running")
            return
        self.arm_cli.call_async(Trigger.Request())


def main(args=None):
    rclpy.init(args=args)
    node = Dashboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
