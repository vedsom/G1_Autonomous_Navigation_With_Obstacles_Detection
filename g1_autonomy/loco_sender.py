#!/usr/bin/env python3
"""Unitree SDK side of the walking link. Deliberately imports NO ROS: ROS 2 Foxy and
unitree_sdk2py cannot share one process (their DDS libraries clash).

Listens on 127.0.0.1 for velocities from cmd_vel_bridge and calls LocoClient.Move() with
them, the same call walk_test.py uses. If the bridge goes silent for 0.3 s while the robot
is moving, it sends the stop sequence itself. On exit it always sends the stop sequence.

usage: loco_sender [--iface eth0] [--port 47011]
"""
import argparse
import signal
import socket

from g1_autonomy.loco_link import HOST, PORT, SenderLogic, serve


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--timeout", type=float, default=0.3)
    a, _unknown = ap.parse_known_args()      # ignore --ros-args added by ros2 launch

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient

    log = lambda m: print("[loco_sender] " + m, flush=True)  # noqa: E731
    ChannelFactoryInitialize(0, a.iface)
    client = LocoClient()
    client.SetTimeout(2.0)
    client.Init()
    logic = SenderLogic(client, timeout=a.timeout)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((HOST, a.port))
    stop = {"now": False}

    def on_signal(signum, _frame):
        stop["now"] = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    log("ready on %s:%d (iface %s); waiting for cmd_vel_bridge" % (HOST, a.port, a.iface))
    try:
        serve(logic, sock, lambda: stop["now"], log=log)
    finally:
        try:
            logic._stop()
            log("exit: stop sent")
        except Exception as exc:
            log("exit: stop FAILED: %r" % (exc,))


if __name__ == "__main__":
    main()
