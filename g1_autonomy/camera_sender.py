#!/usr/bin/env python3
"""Head-camera pictures for the dashboard, taken from Unitree's own video service.

Unitree's videohub service owns the colour camera, so we do not open it: we ask the service
for JPEG samples with the SDK's VideoClient (read-only use of a robot function) and write the
newest one to a file the dashboard serves. Imports NO ROS (ROS 2 Foxy and unitree_sdk2py
cannot share a process), like loco_sender.

    camera_sender [--iface eth0] [--rate 10] [--out /dev/shm/g1_camera.jpg]
    camera_sender --once            # save one picture and exit (quick check)
"""
import argparse
import os
import signal
import sys
import time


def write_atomic(path, data):
    tmp = path + ".tmp"
    with open(tmp, "wb") as f:
        f.write(data)
    os.replace(tmp, path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--rate", type=float, default=10.0)
    ap.add_argument("--out", default="/dev/shm/g1_camera.jpg")
    ap.add_argument("--once", action="store_true")
    ap.add_argument("--width", type=int, default=640, help="shrink to this width (0 = keep)")
    ap.add_argument("--quality", type=int, default=75)
    a, _ = ap.parse_known_args()   # ignore the --ros-args that launch appends

    def log(msg):
        print("[camera_sender] " + msg, flush=True)

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.go2.video.video_client import VideoClient

    shrink = None
    if a.width > 0:
        try:
            import cv2
            import numpy as np

            def shrink(jpg):
                img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                if img is None or img.shape[1] <= a.width:
                    return jpg
                h = int(img.shape[0] * a.width / img.shape[1])
                img = cv2.resize(img, (a.width, h), interpolation=cv2.INTER_AREA)
                ok, out = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, a.quality])
                return out.tobytes() if ok else jpg
        except ImportError:
            log("python3-opencv not found: sending full-size pictures")

    ChannelFactoryInitialize(0, a.iface)
    client = VideoClient()
    client.SetTimeout(3.0)
    client.Init()

    running = [True]
    signal.signal(signal.SIGTERM, lambda *_: running.__setitem__(0, False))
    period = 1.0 / max(0.5, a.rate)
    n, fails, size, t_rep = 0, 0, 0, time.time()
    log("asking Unitree videohub for pictures at %.0f Hz -> %s" % (a.rate, a.out))
    try:
        while running[0]:
            t0 = time.time()
            code, data = client.GetImageSample()
            if code == 0 and data:
                jpg = bytes(data)
                if shrink is not None:
                    jpg = shrink(jpg)
                write_atomic(a.out, jpg)
                n += 1
                size = len(jpg)
                if a.once:
                    log("saved one picture, %d bytes, to %s" % (size, a.out))
                    return 0
            else:
                fails += 1
                if a.once and fails >= 3:
                    log("no picture from videohub (code %s)" % code)
                    return 1
            if time.time() - t_rep >= 5.0:
                log("last 5 s: %d pictures (~%d KB each), %d failed requests"
                    % (n, size // 1024, fails))
                n, fails, t_rep = 0, 0, time.time()
            time.sleep(max(0.0, period - (time.time() - t0)))
    except KeyboardInterrupt:
        pass
    log("exit")
    return 0


if __name__ == "__main__":
    sys.exit(main())
