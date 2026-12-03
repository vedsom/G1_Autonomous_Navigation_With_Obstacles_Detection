#!/usr/bin/env python3
"""Print the Nav2 costmap around the robot as text, to see whether a gap is open to the planner.

    python3 costmap_peek.py            # global costmap, 4 m ahead, 2 m to each side
    python3 costmap_peek.py local      # local costmap instead
    python3 costmap_peek.py global 6 3 # 6 m ahead, 3 m to each side

Read-only: it only listens to topics. Rows run from far (top) to near (bottom), robot facing up.
  R robot   . free   - low cost   + high cost   o too close (robot centre may not go here)
  # obstacle   ? unknown
"""
import math
import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry


def char(v):
    if v < 0:
        return "?"
    if v >= 100:
        return "#"
    if v >= 99:
        return "o"
    if v >= 50:
        return "+"
    if v >= 1:
        return "-"
    return "."


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else "global"
    ahead = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
    side = float(sys.argv[3]) if len(sys.argv) > 3 else 2.0
    topic = "/%s_costmap/costmap" % which
    rclpy.init()
    node = rclpy.create_node("costmap_peek")
    store = {}
    node.create_subscription(OccupancyGrid, topic, lambda m: store.__setitem__("g", m), 1)
    node.create_subscription(Odometry, "/g1/odom", lambda m: store.__setitem__("o", m), 10)
    end = time.time() + 8.0
    while time.time() < end and not ("g" in store and "o" in store):
        rclpy.spin_once(node, timeout_sec=0.2)
    if "g" not in store or "o" not in store:
        sys.exit("No %s or /g1/odom within 8 s: is Nav2 (and bringup) running?" % topic)
    g, o = store["g"], store["o"]
    p, q = o.pose.pose.position, o.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    res, w, h = g.info.resolution, g.info.width, g.info.height
    ox, oy = g.info.origin.position.x, g.info.origin.position.y
    step = 0.1   # metres per printed character
    print("%s, robot at x %.2f y %.2f heading %.0f deg; 1 char = %.1f m; left side is robot's left"
          % (topic, p.x, p.y, math.degrees(yaw), step))
    n_side = int(round(side / step))
    for i in range(int(round(ahead / step)), -6, -1):
        fwd = i * step
        row = []
        for j in range(n_side, -n_side - 1, -1):
            lft = j * step
            if i == 0 and j == 0:
                row.append("R")
                continue
            x = p.x + fwd * math.cos(yaw) - lft * math.sin(yaw)
            y = p.y + fwd * math.sin(yaw) + lft * math.cos(yaw)
            c, r = int((x - ox) / res), int((y - oy) / res)
            row.append(char(g.data[r * w + c]) if 0 <= c < w and 0 <= r < h else " ")
        print("%5.1f m |%s|" % (fwd, "".join(row)))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
