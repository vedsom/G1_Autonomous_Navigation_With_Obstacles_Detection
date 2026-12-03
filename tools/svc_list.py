#!/usr/bin/env python3
"""List the robot's Unitree services and whether they run. Read-only. No ROS needed.

usage: python3 svc_list.py [--iface eth0]
status = 0 means running, 1 means stopped.
"""
import argparse

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.go2.robot_state.robot_state_client import RobotStateClient


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iface", default="eth0")
    a = ap.parse_args()
    ChannelFactoryInitialize(0, a.iface)
    rsc = RobotStateClient()
    rsc.SetTimeout(3.0)
    rsc.Init()
    code, services = rsc.ServiceList()
    if code != 0:
        raise SystemExit("ServiceList failed, code %s" % code)
    for s in services:
        print("%-28s status = %d (%s)  protect = %s"
              % (s.name, s.status, "running" if s.status == 0 else "stopped", s.protect))


if __name__ == "__main__":
    main()
