"""Web side of the demo dashboard: shared state + a small HTTP server (stdlib only, no ROS).

dashboard.py (the ROS node) fills DashboardState; the browser polls:
  GET  /               the page (web/dashboard.html)
  GET  /api/state      JSON: pose, trail, plan, goal, nav, guard, armed, people, events
  GET  /api/cloud      binary: uint32 nLidar, uint32 nDepth, float32 xyz..., float32 xyz...
  GET  /api/map        binary: uint32 n, float32 xyz...   (3D map, once)
  GET  /api/grid       binary: uint32 n, float32 res, float32 xy... (occupied 2D map cells, once)
  GET  /api/camera.jpg latest colour camera frame (404 if none in the last 2 s)
  POST /api/goal {x,y} /api/cancel /api/stop /api/arm   -> queued for the ROS thread
"""
import json
import math
import os
import queue
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np


def voxel_downsample(xyz, voxel, max_points):
    """One point per voxel, then a random subset if still above max_points."""
    xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    if len(xyz) == 0:
        return xyz
    if voxel > 0:
        keys = np.floor(xyz / voxel).astype(np.int64)
        _, idx = np.unique(keys, axis=0, return_index=True)
        xyz = xyz[np.sort(idx)]
    if len(xyz) > max_points:
        rng = np.random.default_rng(0)
        xyz = xyz[np.sort(rng.choice(len(xyz), max_points, replace=False))]
    return xyz


def floor_height(z, bin_size=0.02):
    """Most common height among the lower half of the points (the floor of a scanned room)."""
    z = np.asarray(z, dtype=np.float64)
    if len(z) == 0:
        return 0.0
    lo, mid = np.percentile(z, 0.5), np.percentile(z, 50)
    sel = z[(z >= lo) & (z <= mid)]
    if len(sel) == 0:
        return float(lo)
    nb = max(1, int((mid - lo) / bin_size))
    hist, edges = np.histogram(sel, bins=nb)
    i = int(np.argmax(hist))
    return float((edges[i] + edges[i + 1]) / 2)


def pack_xyz(*arrays):
    head = struct.pack("<" + "I" * len(arrays), *[len(a) for a in arrays])
    return head + b"".join(np.ascontiguousarray(a, dtype=np.float32).tobytes() for a in arrays)


class DashboardState:
    def __init__(self, trail_max=1500):
        self.lock = threading.Lock()
        self.pose = None          # (x, y, yaw, t)
        self.speed = 0.0
        self.trail = []
        self.trail_max = trail_max
        self.plan = []
        self.goal = None          # (x, y) last goal we know of
        self.nav = {"state": "idle", "t": time.time()}
        self.guard = {"state": "idle", "scale": 1.0}
        self.armed = None
        self.people = []
        self._announced = set()
        self.events = []
        self.lidar = np.zeros((0, 3), np.float32)
        self.depth = np.zeros((0, 3), np.float32)
        self.depth_t = 0.0
        self.map_bytes = pack_xyz(np.zeros((0, 3), np.float32))
        self.map_info = {"points": 0, "floor": None, "file": ""}
        self.grid_bytes = struct.pack("<If", 0, 0.05)
        self.grid_cells = 0
        self.control = True
        self.camera_jpg = None
        self.camera_t = 0.0
        self.requests = queue.Queue()

    # -- writers (ROS thread) ---------------------------------------------
    def event(self, text):
        with self.lock:
            self.events.append([round(time.time(), 1), text])
            self.events = self.events[-12:]

    def set_pose(self, x, y, yaw, t):
        with self.lock:
            if self.pose is not None:
                dt = t - self.pose[3]
                if 0.02 < dt < 1.0:
                    v = math.hypot(x - self.pose[0], y - self.pose[1]) / dt
                    self.speed = 0.7 * self.speed + 0.3 * v
                    if self.speed < 0.05:     # pose jitter while standing
                        self.speed *= 0.5
            self.pose = (x, y, yaw, t)
            if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 0.05:
                self.trail.append((round(x, 3), round(y, 3)))
                self.trail = self.trail[-self.trail_max:]

    def set_nav(self, state):
        with self.lock:
            changed = self.nav["state"] != state
            if changed:
                self.nav = {"state": state, "t": time.time()}
        if changed and state != "idle":
            self.event("Navigation: %s" % state)

    def set_guard(self, state, scale):
        with self.lock:
            changed = self.guard["state"] != state
            self.guard = {"state": state, "scale": round(scale, 2)}
        if changed and state == "stop":
            self.event("Safety guard: STOP (obstacle ahead)")

    def set_armed(self, armed):
        with self.lock:
            changed = self.armed != armed
            self.armed = armed
        if changed:
            self.event("Robot %s" % ("ARMED" if armed else "disarmed"))

    def set_people(self, tracks):
        with self.lock:
            self.people = tracks
            new = [p["id"] for p in tracks if p["kind"] == "person" and p["id"] not in self._announced]
            self._announced.update(new)
            self._announced &= {p["id"] for p in tracks} | set(new)
        for pid in new:
            self.event("Person #%d detected" % pid)

    def set_map(self, xyz, floor, path):
        b = pack_xyz(xyz)
        with self.lock:
            self.map_bytes = b
            self.map_info = {"points": int(len(xyz)), "floor": floor, "file": path}

    def set_grid(self, cells_xy, res):
        b = struct.pack("<If", len(cells_xy), res) + \
            np.ascontiguousarray(cells_xy, dtype=np.float32).tobytes()
        with self.lock:
            self.grid_bytes = b
            self.grid_cells = int(len(cells_xy))

    # -- readers (HTTP threads) -------------------------------------------
    def state_json(self):
        now = time.time()
        with self.lock:
            pose = None
            if self.pose is not None:
                x, y, yaw, t = self.pose
                pose = {"x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 4),
                        "age": round(now - t, 2)}
            trail = self.trail[::max(1, len(self.trail) // 600)] + self.trail[-1:]
            goal = self.goal
            dist = None
            if goal and pose:
                dist = round(math.hypot(goal[0] - pose["x"], goal[1] - pose["y"]), 2)
            return json.dumps({
                "t": now, "pose": pose, "speed": round(self.speed, 2), "trail": trail,
                "plan": self.plan, "goal": goal, "goal_dist": dist,
                "nav": {"state": self.nav["state"], "for": round(now - self.nav["t"], 1)},
                "guard": self.guard, "armed": self.armed, "people": self.people,
                "events": self.events, "lidar_n": int(len(self.lidar)),
                "depth_on": (now - self.depth_t) < 1.0, "map": self.map_info,
                "grid_cells": self.grid_cells, "control": self.control,
                "camera_on": self.camera_jpg is not None and now - self.camera_t < 2.0,
            }).encode()

    def cloud_bytes(self):
        with self.lock:
            depth = self.depth if time.time() - self.depth_t < 1.0 else self.depth[:0]
            return pack_xyz(self.lidar, depth)


def make_handler(state, html_path):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, body, ctype, code=200):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            try:
                if path in ("/", "/index.html"):
                    with open(html_path, "rb") as f:
                        self._send(f.read(), "text/html; charset=utf-8")
                elif path == "/api/state":
                    self._send(state.state_json(), "application/json")
                elif path == "/api/cloud":
                    self._send(state.cloud_bytes(), "application/octet-stream")
                elif path == "/api/map":
                    with state.lock:
                        b = state.map_bytes
                    self._send(b, "application/octet-stream")
                elif path == "/api/camera.jpg":
                    with state.lock:
                        b = state.camera_jpg if time.time() - state.camera_t < 2.0 else None
                    if b is None:
                        self._send(b"no camera", "text/plain", 404)
                    else:
                        self._send(b, "image/jpeg")
                elif path == "/api/grid":
                    with state.lock:
                        b = state.grid_bytes
                    self._send(b, "application/octet-stream")
                else:
                    self._send(b"not found", "text/plain", 404)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):
            path = self.path.split("?")[0]
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                body = {}
            name = path.rsplit("/", 1)[-1]
            if path.startswith("/api/") and name in ("goal", "cancel", "stop", "arm"):
                if name != "stop" and not state.control:
                    return self._send(b'{"ok":false,"msg":"control disabled"}',
                                      "application/json", 403)
                if name == "goal":
                    try:
                        body = {"x": float(body["x"]), "y": float(body["y"])}
                    except (KeyError, TypeError, ValueError):
                        return self._send(b'{"ok":false,"msg":"need x and y"}',
                                          "application/json", 400)
                state.requests.put((name, body))
                return self._send(b'{"ok":true}', "application/json")
            self._send(b'{"ok":false}', "application/json", 404)

    return Handler


def serve(state, html_path, port=8080, host="0.0.0.0"):
    """Start the HTTP server in a daemon thread and return it."""
    if not os.path.isfile(html_path):
        raise FileNotFoundError(html_path)
    srv = ThreadingHTTPServer((host, port), make_handler(state, html_path))
    srv.daemon_threads = True
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    return srv
