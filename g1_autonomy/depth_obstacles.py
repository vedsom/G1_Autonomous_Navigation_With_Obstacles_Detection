#!/usr/bin/env python3
"""Head RealSense depth camera -> obstacle points in base_link (/g1/depth_points_base).

Covers what the head LiDAR sees poorly: the floor area 0.45 to ~1.7 m in front of the robot
and low objects (from 6 cm high). The floor plane is re-fitted every frame so head sway does
not turn the floor into obstacles (see depth_logic.py). pyrealsense2 talks USB directly and
does not use DDS, so unlike the Unitree SDK it can share a process with ROS.

Clouds are stamped with the latest /g1/odom stamp (same clock as the map->base_link TF from
slam_adapter) so costmaps can transform them; without a fresh pose they are stamped "now".
"""
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, PointCloud2, PointField

from g1_autonomy.depth_logic import FloorTracker, obstacle_points, plane_from_mount, to_base


class DepthObstacles(Node):
    def __init__(self):
        super().__init__("depth_obstacles")
        p = self.declare_parameter
        p("width", 640)
        p("height", 480)
        p("fps", 15)
        p("decimation", 2)
        p("cam_height", 1.181)        # from tools/depth_probe.py
        p("cam_tilt_down_deg", 49.9)
        p("cam_roll_deg", 0.6)
        p("cam_x", 0.05)              # camera ahead of base_link (m); not observable from the floor
        p("z_min", 0.06)
        p("z_max", 1.5)
        p("body_x", 0.50)             # ignore a box in front of the body (own legs and arms)
        p("body_half_width", 0.50)
        p("max_range", 2.5)
        p("fit_points", 3000)
        p("topic", "/g1/depth_points_base")
        p("color", False)             # also stream the colour camera (JPEG) for the dashboard
        p("color_rate", 10.0)         # Hz of published JPEGs
        p("color_quality", 70)
        p("color_topic", "/g1/camera/color/compressed")
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.cfg = {n: gp(n) for n in ("cam_x", "z_min", "z_max", "body_x", "body_half_width",
                                       "max_range", "fit_points")}

        import pyrealsense2 as rs
        self.rs = rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, int(gp("width")), int(gp("height")), rs.format.z16,
                          int(gp("fps")))
        self._jpeg = self._jpeg_encoder(int(gp("color_quality"))) if gp("color") else None
        self.color_on = False
        if self._jpeg is not None:
            cfg.enable_stream(rs.stream.color, 640, 480, self._jpeg[1], int(gp("fps")))
            try:
                self.pipe.start(cfg)
                self.color_on = True
            except Exception as e:  # noqa: BLE001 - never lose the depth guard over the view
                self.get_logger().warn("colour stream failed (%s); depth only" % e)
                cfg = rs.config()
                cfg.enable_stream(rs.stream.depth, int(gp("width")), int(gp("height")),
                                  rs.format.z16, int(gp("fps")))
                self.pipe.start(cfg)
        else:
            self.pipe.start(cfg)
        self._color_period = 1.0 / max(0.5, float(gp("color_rate")))
        self._color_last = 0.0
        self.color_pub = self.create_publisher(
            CompressedImage, gp("color_topic"),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)) if self.color_on else None
        self.dec = None
        if int(gp("decimation")) > 1:
            self.dec = rs.decimation_filter()
            self.dec.set_option(rs.option.filter_magnitude, int(gp("decimation")))
        self.pc = rs.pointcloud()
        self.tracker = FloorTracker(plane_from_mount(gp("cam_height"), gp("cam_tilt_down_deg"),
                                                     gp("cam_roll_deg")))
        self.rng = np.random.RandomState(0)

        self._odom_stamp = None
        self._odom_wall = None
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, "/g1/odom", self._on_odom, 10)
        self.pub = self.create_publisher(PointCloud2, gp("topic"), qos)
        self._last_frame = time.monotonic()
        self._n = {"frames": 0, "obs": 0, "near": []}
        self.create_timer(1.0 / 60.0, self._poll)
        self.create_timer(5.0, self._report)
        self.get_logger().info("depth_obstacles up: %dx%d @ %d fps, decimation %d -> %s%s"
                               % (gp("width"), gp("height"), gp("fps"), gp("decimation"),
                                  gp("topic"), "; colour view -> " + gp("color_topic")
                                  if self.color_on else ""))

    def _jpeg_encoder(self, quality):
        """(encode(np_image) -> bytes, realsense colour format), or None if no encoder."""
        rs = self.rs
        try:
            import cv2
            return (lambda img: cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])[1]
                    .tobytes(), rs.format.bgr8)
        except ImportError:
            pass
        try:
            import io
            from PIL import Image

            def enc(img):
                b = io.BytesIO()
                Image.fromarray(img).save(b, format="JPEG", quality=quality)
                return b.getvalue()
            return (enc, rs.format.rgb8)
        except ImportError:
            self.get_logger().warn("colour view needs python3-opencv or PIL; not available")
            return None

    def _color(self, frames):
        now = time.monotonic()
        if now - self._color_last < self._color_period:
            return
        c = frames.get_color_frame()
        if not c:
            return
        self._color_last = now
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera_color"
        msg.format = "jpeg"
        msg.data = self._jpeg[0](np.asanyarray(c.get_data()))
        self.color_pub.publish(msg)

    def _on_odom(self, msg):
        self._odom_stamp = msg.header.stamp
        self._odom_wall = time.monotonic()

    def _poll(self):
        frames = self.pipe.poll_for_frames()
        if not frames:
            if time.monotonic() - self._last_frame > 1.0:
                self.get_logger().warn("no depth frames for over 1 s", throttle_duration_sec=5.0)
            return
        if self.color_on:
            try:
                self._color(frames)
            except Exception as e:  # noqa: BLE001 - the view must never stop the depth guard
                self.get_logger().warn("colour frame skipped: %s" % e, throttle_duration_sec=5.0)
        depth = frames.get_depth_frame()
        if not depth:
            return
        self._last_frame = time.monotonic()
        if self.dec is not None:
            depth = self.dec.process(depth)
        v = np.asanyarray(self.pc.calculate(depth).get_vertices()).view(np.float32).reshape(-1, 3)
        v = v[(v[:, 2] > 0.2) & (v[:, 2] < 4.0)].astype(np.float64)
        if len(v) < 100:
            return
        k = int(self.cfg["fit_points"])
        sample = v if len(v) <= k else v[self.rng.choice(len(v), k, replace=False)]
        plane, _ok = self.tracker.update(sample, rng=self.rng)
        obs = obstacle_points(to_base(v, plane, cam_x=self.cfg["cam_x"]),
                              z_min=self.cfg["z_min"], z_max=self.cfg["z_max"],
                              body_x=self.cfg["body_x"],
                              body_half_width=self.cfg["body_half_width"],
                              max_range=self.cfg["max_range"])
        self._publish(obs)
        self._n["frames"] += 1
        self._n["obs"] += len(obs)
        ahead = obs[np.abs(obs[:, 1]) <= 0.4] if len(obs) else obs
        if len(ahead):
            self._n["near"].append(float(ahead[:, 0].min()))

    def _publish(self, pts):
        fresh = self._odom_wall is not None and time.monotonic() - self._odom_wall < 0.5
        out = PointCloud2()
        out.header.stamp = self._odom_stamp if fresh else self.get_clock().now().to_msg()
        out.header.frame_id = "base_link"
        out.height = 1
        out.width = int(len(pts))
        out.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate("xyz")]
        out.is_bigendian = False
        out.point_step = 12
        out.row_step = 12 * out.width
        out.is_dense = True
        out.data = np.ascontiguousarray(pts, dtype="<f4").tobytes()
        self.pub.publish(out)

    def _report(self):
        t = self.tracker
        n = self._n
        near = ("nearest ahead %.2f m" % min(n["near"])) if n["near"] else "nothing ahead"
        self.get_logger().info(
            "last 5 s: %d frames, floor fit %d/%d (height %.3f m), ~%d obstacle points/frame, %s"
            % (n["frames"], t.good, t.total, t.plane.d, n["obs"] // max(1, n["frames"]), near))
        t.good = t.total = 0
        self._n = {"frames": 0, "obs": 0, "near": []}

    def shutdown(self):
        try:
            self.pipe.stop()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = DepthObstacles()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
