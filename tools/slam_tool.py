"""Unitree SLAM service client (run on the robot).
usage: python3 slam_tool.py start | save PATH.pcd | reloc PATH.pcd [X Y YAW_DEG] | close
PATH is on the robot's INTERNAL computer (e.g. /home/unitree/test1.pcd), not this one.
reloc = localize in a saved map. X Y YAW_DEG is the robot's rough position relative to
where mapping started (x forward, y left, metres; yaw in degrees, left positive).
Default 0 0 0 = standing on the start spot.
None of these commands make the robot walk.
"""
import json
import math
import sys

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.rpc.client import Client

APIS = {"start": 1801, "save": 1802, "reloc": 1804, "close": 1901}


class SlamClient(Client):
    def __init__(self):
        super().__init__("slam_operate", False)

    def Init(self):
        self._SetApiVerson("1.0.0.1")
        for api in APIS.values():
            self._RegistApi(api, 0)

    def call(self, api, data):
        return self._Call(api, json.dumps({"data": data}))


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd not in APIS or (cmd in ("save", "reloc") and len(sys.argv) < 3):
        sys.exit(__doc__)
    if cmd == "start":
        data = {"slam_type": "indoor"}
    elif cmd == "save":
        data = {"address": sys.argv[2]}
    elif cmd == "reloc":
        x, y, yaw = (float(v) for v in (sys.argv[3:6] + ["0", "0", "0"])[:3])
        h = math.radians(yaw) / 2.0
        data = {"x": x, "y": y, "z": 0.0, "q_x": 0.0, "q_y": 0.0,
                "q_z": math.sin(h), "q_w": math.cos(h), "address": sys.argv[2]}
        print("initial guess: x %.2f m, y %.2f m, yaw %.1f deg" % (x, y, yaw))
    else:
        data = {}
    ChannelFactoryInitialize(0, "eth0")
    c = SlamClient()
    c.SetTimeout(20.0)
    c.Init()
    code, resp = c.call(APIS[cmd], data)
    print("return code:", code)
    print("response:", resp)


if __name__ == "__main__":
    main()
