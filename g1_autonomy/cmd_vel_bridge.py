#!/usr/bin/env python3
"""cmd_vel -> Unitree G1 locomotion bridge with arming, watchdog and rate limiting.

Safety behaviour:
  * Starts DISARMED: nothing is sent to the robot until the arm service is called.
  * Watchdog: if no cmd_vel arrives for `cmd_timeout` s, the target becomes zero.
  * Velocity clamp + acceleration limit (see velocity_limiter.py) on every tick.
  * Each SDK command carries a short duration so the robot itself stops if this node dies.
  * It never changes the robot's FSM mode unless `auto_start` is true. Put the robot in
    its walking mode with the remote first.

Backends: `dry_run` (log only, default) and `unitree`. With `unitree` the velocities go to
the separate loco_sender process (Unitree SDK, no ROS) over 127.0.0.1, because ROS 2 Foxy
and unitree_sdk2py cannot run in one process. bringup.launch.py starts loco_sender.
"""
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from g1_autonomy.loco_link import PORT, UdpBackend
from g1_autonomy.velocity_limiter import Limits, VelocityLimiter


class DryRunBackend:
    def __init__(self, logger):
        self._log = logger

    def move(self, vx, vy, wz, duration):
        self._log.info("[dry_run] move vx=%.3f vy=%.3f wz=%.3f" % (vx, vy, wz),
                       throttle_duration_sec=1.0)
        return 0

    def stop(self):
        self._log.info("[dry_run] stop")
        return 0

    def start(self):
        self._log.info("[dry_run] start (walking FSM)")
        return 0


class CmdVelBridge(Node):
    def __init__(self):
        super().__init__("cmd_vel_bridge")
        d = Limits()
        self.declare_parameter("backend", "dry_run")
        self.declare_parameter("network_interface", "eth0")   # used by loco_sender
        self.declare_parameter("loco_port", PORT)
        self.declare_parameter("input_topic", "/cmd_vel_guarded")
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("command_duration", 0.5)
        self.declare_parameter("auto_start", False)
        self.declare_parameter("max_vx", d.max_vx)
        self.declare_parameter("min_vx", d.min_vx)
        self.declare_parameter("max_vy", d.max_vy)
        self.declare_parameter("max_wz", d.max_wz)
        self.declare_parameter("acc_xy", d.acc_xy)
        self.declare_parameter("dec_xy", d.dec_xy)
        self.declare_parameter("acc_wz", d.acc_wz)
        self.declare_parameter("dec_wz", d.dec_wz)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.limiter = VelocityLimiter(Limits(
            max_vx=gp("max_vx"), min_vx=gp("min_vx"), max_vy=gp("max_vy"),
            max_wz=gp("max_wz"), acc_xy=gp("acc_xy"), dec_xy=gp("dec_xy"),
            acc_wz=gp("acc_wz"), dec_wz=gp("dec_wz")))
        self.cmd_timeout = float(gp("cmd_timeout"))
        self.duration = float(gp("command_duration"))
        self.auto_start = bool(gp("auto_start"))
        rate = float(gp("rate_hz"))

        backend = gp("backend")
        if backend == "unitree":
            self.backend = UdpBackend(self.get_logger(), port=int(gp("loco_port")))
        elif backend == "dry_run":
            self.backend = DryRunBackend(self.get_logger())
        else:
            raise ValueError("backend must be 'dry_run' or 'unitree', got %r" % backend)

        self.armed = False
        self._target = (0.0, 0.0, 0.0)
        self._last_cmd_time = None
        self._last_tick = time.monotonic()
        self._sent_nonzero = False

        self.create_subscription(Twist, gp("input_topic"), self._on_cmd, 10)
        self.create_service(Trigger, "~/arm", self._arm)
        self.create_service(Trigger, "~/disarm", self._disarm)
        # latched armed state for the dashboard (read-only for everyone else)
        self._armed_pub = self.create_publisher(
            Bool, "~/armed", QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0, self._publish_armed)
        self._publish_armed()
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().warn(
            "cmd_vel_bridge up (backend=%s). DISARMED. Arm with: "
            "ros2 service call /cmd_vel_bridge/arm std_srvs/srv/Trigger" % backend)

    # -- callbacks ---------------------------------------------------------
    def _on_cmd(self, msg):
        self._target = (msg.linear.x, msg.linear.y, msg.angular.z)
        self._last_cmd_time = time.monotonic()

    def _arm(self, _req, resp):
        self.limiter.reset()
        self._target = (0.0, 0.0, 0.0)
        self._last_cmd_time = None
        if hasattr(self.backend, "reset"):
            self.backend.reset()
        if self.auto_start:
            self.backend.start()
        self.armed = True
        self._publish_armed()
        resp.success = True
        resp.message = "armed"
        self.get_logger().warn("ARMED")
        return resp

    def _disarm(self, _req, resp):
        self._stop_now()
        resp.success = True
        resp.message = "disarmed"
        return resp

    def _stop_now(self):
        was_armed = self.armed
        self.armed = False
        self._publish_armed()
        self.limiter.reset()
        self._target = (0.0, 0.0, 0.0)
        if was_armed:
            self.backend.stop()
            self.get_logger().warn("DISARMED, StopMove sent")

    def _publish_armed(self):
        self._armed_pub.publish(Bool(data=bool(self.armed)))

    def _tick(self):
        now = time.monotonic()
        dt = now - self._last_tick
        self._last_tick = now
        if not self.armed:
            return

        stale = (self._last_cmd_time is None) or (now - self._last_cmd_time > self.cmd_timeout)
        tgt = (0.0, 0.0, 0.0) if stale else self._target
        if stale and self._sent_nonzero:
            self.get_logger().warn("cmd_vel stale (> %.2fs), ramping to zero" % self.cmd_timeout,
                                   throttle_duration_sec=2.0)

        vx, vy, wz = self.limiter.step(tgt[0], tgt[1], tgt[2], dt)
        try:
            code = self.backend.move(vx, vy, wz, self.duration)
        except Exception as exc:  # SDK/DDS failure: stop trying to drive
            self.get_logger().error("backend.move failed: %r; disarming" % (exc,))
            self._stop_now()
            return
        if not isinstance(self.backend, DryRunBackend) and \
                (abs(vx) > 1e-3 or abs(vy) > 1e-3 or abs(wz) > 1e-3 or self._sent_nonzero):
            self.get_logger().info("sent vx=%.3f vy=%.3f wz=%.3f (sdk code %s)"
                                   % (vx, vy, wz, code), throttle_duration_sec=1.0)
        if code not in (0, None) and self.armed:
            self.get_logger().error("backend.move returned code %s" % code,
                                    throttle_duration_sec=2.0)
        self._sent_nonzero = any(abs(v) > 1e-3 for v in (vx, vy, wz))

    def shutdown(self):
        try:
            self._stop_now()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelBridge()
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
