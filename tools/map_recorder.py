"""Record Unitree SLAM point topics into PCD files in ~/maps. Stop with Ctrl-C.
Run on the robot with ROS 2 sourced. Start it BEFORE `slam_tool.py start`.
"""
import os

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

VOXEL = 0.05
TOPICS = {"/unitree/slam_mapping/points": "mapping_points",
          "/unitree/slam_relocation/global_map": "global_map",
          "/unitree/slam_relocation/points": "relocation_points"}
DT = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def to_xyz(msg):
    pre = ">" if msg.is_bigendian else "<"
    f = {x.name: x for x in msg.fields}
    dt = np.dtype({"names": ["x", "y", "z"],
                   "formats": [pre + DT[f[a].datatype] for a in "xyz"],
                   "offsets": [f[a].offset for a in "xyz"],
                   "itemsize": msg.point_step})
    arr = np.frombuffer(bytes(msg.data), dtype=dt, count=msg.width * msg.height)
    xyz = np.stack([arr["x"], arr["y"], arr["z"]], axis=1).astype(np.float64)
    return xyz[np.isfinite(xyz).all(axis=1)]


class Recorder(Node):
    def __init__(self):
        super().__init__("map_recorder")
        self.chunks = {n: [] for n in TOPICS.values()}
        self.count = {n: 0 for n in TOPICS.values()}
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic, name in TOPICS.items():
            self.create_subscription(PointCloud2, topic,
                                     lambda m, n=name: self.on_cloud(m, n), qos)
        print("recording... Ctrl-C to stop and save")

    def on_cloud(self, msg, name):
        xyz = to_xyz(msg)
        self.count[name] += 1
        if self.count[name] == 1 or self.count[name] % 50 == 0:
            print("[%s] msg %d frame_id=%s points=%d"
                  % (name, self.count[name], msg.header.frame_id, len(xyz)), flush=True)
        if len(xyz):
            self.chunks[name].append(np.floor(xyz / VOXEL).astype(np.int32))
            if len(self.chunks[name]) >= 20:
                self.compact(name)

    def compact(self, name):
        if self.chunks[name]:
            self.chunks[name] = [np.unique(np.concatenate(self.chunks[name]), axis=0)]

    def save(self):
        out = os.path.expanduser("~/maps")
        os.makedirs(out, exist_ok=True)
        for name in self.chunks:
            self.compact(name)
            if not self.chunks[name]:
                print("[%s] no data received" % name)
                continue
            xyz = ((self.chunks[name][0] + 0.5) * VOXEL).astype("<f4")
            path = os.path.join(out, name + ".pcd")
            with open(path, "wb") as fh:
                fh.write(("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
                          "COUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                          "POINTS %d\nDATA binary\n" % (len(xyz), len(xyz))).encode())
                fh.write(xyz.tobytes())
            print("[%s] %d msgs -> %s (%d points)" % (name, self.count[name], path, len(xyz)))


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.save()


if __name__ == "__main__":
    main()
