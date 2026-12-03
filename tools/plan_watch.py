#!/usr/bin/env python3
"""Print one line per new global plan, to see if the planner flips between routes.

    python3 plan_watch.py        # run in a spare terminal during a goal; Ctrl-C to stop

Read-only. Each line: time, plan length, and the direction of the path 1 m and 2 m along it
relative to where the robot faces (+ = left, - = right). A route flip shows up as the
length jumping and the 1 m / 2 m directions swinging, e.g. +5 deg -> -70 deg.
"""
import math
import time

import rclpy
from nav_msgs.msg import Odometry, Path


def main():
    rclpy.init()
    node = rclpy.create_node("plan_watch")
    st = {"o": None, "t0": time.time()}

    def on_odom(m):
        st["o"] = m

    def at_dist(poses, d):
        run = 0.0
        for a, b in zip(poses, poses[1:]):
            pa, pb = a.pose.position, b.pose.position
            run += math.hypot(pb.x - pa.x, pb.y - pa.y)
            if run >= d:
                return pb
        return poses[-1].pose.position if poses else None

    def on_plan(msg):
        o, ps = st["o"], msg.poses
        if o is None or len(ps) < 2:
            print("%6.1f s  plan with %d poses" % (time.time() - st["t0"], len(ps)))
            return
        p, q = o.pose.pose.position, o.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        length = sum(math.hypot(b.pose.position.x - a.pose.position.x,
                                b.pose.position.y - a.pose.position.y) for a, b in zip(ps, ps[1:]))
        dirs = []
        for d in (1.0, 2.0):
            t = at_dist(ps, d)
            ang = math.atan2(t.y - p.y, t.x - p.x) - yaw
            dirs.append(math.degrees(math.atan2(math.sin(ang), math.cos(ang))))
        print("%6.1f s  length %5.2f m   at 1 m: %+5.0f deg   at 2 m: %+5.0f deg"
              % (time.time() - st["t0"], length, dirs[0], dirs[1]))

    node.create_subscription(Odometry, "/g1/odom", on_odom, 10)
    node.create_subscription(Path, "/plan", on_plan, 10)
    print("watching /plan (Ctrl-C to stop)")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
