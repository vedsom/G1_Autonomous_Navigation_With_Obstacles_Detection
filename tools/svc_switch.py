#!/usr/bin/env python3
"""Turn the two Unitree services this project needs on (or back off). No ROS needed.

usage: python3 svc_switch.py on|off [--iface eth0]
Services: lidar_driver (raw head LiDAR) and unitree_slam (mapping + relocalization).
They are Unitree's own services; this only switches them, it changes nothing in them.
"""
import argparse
import time

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.go2.robot_state.robot_state_client import RobotStateClient

SERVICES = ("lidar_driver", "unitree_slam")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("state", choices=("on", "off"))
    ap.add_argument("--iface", default="eth0")
    a = ap.parse_args()
    ChannelFactoryInitialize(0, a.iface)
    rsc = RobotStateClient()
    rsc.SetTimeout(3.0)
    rsc.Init()
    for name in SERVICES:
        code = rsc.ServiceSwitch(name, a.state == "on")
        print("%s %s: code %s" % (name, a.state, code))
        time.sleep(0.5)


if __name__ == "__main__":
    main()
