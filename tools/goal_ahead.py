#!/usr/bin/env python3
"""Send a Nav2 goal relative to where the robot stands now. Asks before sending.

usage: python3 goal_ahead.py [AHEAD_M] [LEFT_M]
       python3 goal_ahead.py --map X Y      (a position in the map, e.g. from map_picker.html)
  python3 goal_ahead.py 2        -> 2 m straight ahead
  python3 goal_ahead.py -2       -> 2 m behind (turns around first)
  python3 goal_ahead.py 1.5 1    -> 1.5 m ahead and 1 m to the left
Needs the bringup (for /g1/odom) and nav.launch.py running. Ctrl-C cancels the goal.
"""
import math
import sys
import time

import rclpy
from action_msgs.srv import CancelGoal
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient

STATUS = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}


def wait_pose(node, store, timeout=5.0):
    store.pop("m", None)
    end = time.time() + timeout
    while rclpy.ok() and "m" not in store and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    return store.get("m")


def xy_yaw(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    return p.x, p.y, 2.0 * math.atan2(q.z, q.w)


def stop_controller(node):
    """Cancel every FollowPath / ComputePathToPose goal. Foxy can abort the navigation while the
    controller keeps following its last path (seen 2 Dec: it walked ~7 s after ABORTED)."""
    for name in ("/follow_path/_action/cancel_goal", "/compute_path_to_pose/_action/cancel_goal"):
        cli = node.create_client(CancelGoal, name)
        if cli.wait_for_service(timeout_sec=1.0):
            fut = cli.call_async(CancelGoal.Request())   # empty request = cancel all goals
            rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
        node.destroy_client(cli)


def main():
    absolute = len(sys.argv) > 1 and sys.argv[1] == "--map"
    if absolute and len(sys.argv) < 4:
        sys.exit(__doc__)
    ahead = left = 0.0
    if not absolute:
        ahead = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
        left = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    rclpy.init()
    node = rclpy.create_node("goal_ahead")
    store = {}
    node.create_subscription(Odometry, "/g1/odom", lambda m: store.__setitem__("m", m), 10)

    m = wait_pose(node, store)
    if m is None:
        sys.exit("No /g1/odom in 5 s: is bringup running and SLAM localized?")
    x, y, yaw = xy_yaw(m)
    print("robot now : x %.2f  y %.2f  heading %.1f deg" % (x, y, math.degrees(yaw)))
    if absolute:
        gx, gy = float(sys.argv[2]), float(sys.argv[3])
        print("goal      : x %.2f  y %.2f  (map position, %.2f m away in a straight line)"
              % (gx, gy, math.hypot(gx - x, gy - y)))
    else:
        gx = x + ahead * math.cos(yaw) - left * math.sin(yaw)
        gy = y + ahead * math.sin(yaw) + left * math.cos(yaw)
        print("goal      : x %.2f  y %.2f  (%.2f m ahead, %.2f m left)" % (gx, gy, ahead, left))
    if input("Send this goal? [y/N] ").strip().lower() != "y":
        sys.exit("not sent")

    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    if not client.wait_for_server(timeout_sec=10.0):
        sys.exit("Nav2 is not running (no navigate_to_pose server)")
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.pose.position.x = gx
    goal.pose.pose.position.y = gy
    goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
    goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

    fut = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut)
    handle = fut.result()
    if not handle.accepted:
        sys.exit("goal rejected")
    print("goal accepted; Ctrl-C cancels it")
    res = handle.get_result_async()
    try:
        rclpy.spin_until_future_complete(node, res)
    except KeyboardInterrupt:
        print("cancelling...")
        c = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, c, timeout_sec=3.0)
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(node, res, timeout_sec=5.0)
    status = res.result().status if res.done() else -1
    print("result    :", STATUS.get(status, "status %d" % status))
    if status != 4:   # anything but SUCCEEDED: make sure the controller stops too
        stop_controller(node)
        print("            (controller told to stop as well)")

    m = wait_pose(node, store)
    if m is not None:
        x2, y2, yaw2 = xy_yaw(m)
        print("robot end : x %.2f  y %.2f  heading %.1f deg" % (x2, y2, math.degrees(yaw2)))
        print("walked %.2f m; %.2f m from the goal; heading changed %.1f deg"
              % (math.hypot(x2 - x, y2 - y), math.hypot(gx - x2, gy - y2),
                 math.degrees(math.atan2(math.sin(yaw2 - yaw), math.cos(yaw2 - yaw)))))
    client.destroy()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
