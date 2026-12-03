"""People / new-object detection and tracking from LiDAR points in the map frame (pure numpy).

Idea: anything the LiDAR sees that is NOT in the saved 2D map is a "new" thing. Group those
points into clusters on the floor plane; clusters with a person-like size are tracked over time.
A track is called a person once its smoothed position has moved (people walk); otherwise it
is shown as an "object" (e.g. a chair that was not there when the map was made).

The head LiDAR (1.2 m up, upside down) sees up to only a few degrees above horizontal, so a
person 1 m away shows up to about 1.3 m; the size limits below allow for that.
"""
import math

import numpy as np


class StaticMask:
    """Cells that are occupied in the saved map, grown by `grow` cells."""

    def __init__(self, data, width, height, res, origin_x, origin_y, grow=2, occupied=65):
        occ = (np.asarray(data, dtype=np.int16).reshape(height, width) >= occupied)
        g = occ.copy()
        for dy in range(-grow, grow + 1):
            for dx in range(-grow, grow + 1):
                if dx == 0 and dy == 0:
                    continue
                g |= np.roll(np.roll(occ, dy, axis=0), dx, axis=1)
        self.mask = g
        self.w, self.h, self.res = width, height, res
        self.ox, self.oy = origin_x, origin_y

    def is_static(self, xy):
        c = np.floor((xy[:, 0] - self.ox) / self.res).astype(np.int64)
        r = np.floor((xy[:, 1] - self.oy) / self.res).astype(np.int64)
        inside = (c >= 0) & (c < self.w) & (r >= 0) & (r < self.h)
        out = np.zeros(len(xy), dtype=bool)
        out[inside] = self.mask[r[inside], c[inside]]
        return out


def cluster_xy(xy, cell=0.12):
    """Connected components of points on a floor grid (8-neighbour). Returns label per point."""
    if len(xy) == 0:
        return np.zeros(0, dtype=np.int64)
    keys = np.floor(xy / cell).astype(np.int64)
    cells = {}
    for i, k in enumerate(map(tuple, keys)):
        cells.setdefault(k, []).append(i)
    labels = np.full(len(xy), -1, dtype=np.int64)
    seen = {}
    n = 0
    for start in cells:
        if start in seen:
            continue
        stack = [start]
        seen[start] = n
        while stack:
            cx, cy = stack.pop()
            for i in cells[(cx, cy)]:
                labels[i] = n
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nb = (cx + dx, cy + dy)
                    if nb in cells and nb not in seen:
                        seen[nb] = n
                        stack.append(nb)
        n += 1
    return labels


def detect(points, robot_xy, static=None, z_min=0.25, z_max=2.1, min_range=0.45,
           max_range=7.0, min_points=8, max_size=1.0, min_top=0.9, min_span=0.5):
    """Map-frame points (N,3), z = height above floor -> list of detections.

    Each detection: dict(x, y, top, size, n).
    """
    p = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    if len(p) == 0:
        return []
    d = np.hypot(p[:, 0] - robot_xy[0], p[:, 1] - robot_xy[1])
    p = p[(p[:, 2] > z_min) & (p[:, 2] < z_max) & (d > min_range) & (d < max_range)]
    if static is not None and len(p):
        p = p[~static.is_static(p[:, :2])]
    if len(p) < min_points:
        return []
    labels = cluster_xy(p[:, :2])
    out = []
    for lab in range(labels.max() + 1):
        c = p[labels == lab]
        if len(c) < min_points:
            continue
        ext = c[:, :2].max(axis=0) - c[:, :2].min(axis=0)
        size = float(max(ext))
        top, bottom = float(c[:, 2].max()), float(c[:, 2].min())
        if size > max_size or size < 0.08 or top < min_top or top - bottom < min_span:
            continue
        out.append({"x": float(np.median(c[:, 0])), "y": float(np.median(c[:, 1])),
                    "top": top, "size": size, "n": int(len(c))})
    return out


class Tracker:
    """Greedy nearest-neighbour tracker with constant-velocity smoothing."""

    def __init__(self, gate=1.0, confirm_hits=5, drop_after=1.5, person_move=0.6,
                 person_max_size=0.8, person_min_top=1.0):
        self.gate, self.confirm, self.drop = gate, confirm_hits, drop_after
        self.person_move = person_move
        self.person_max_size, self.person_min_top = person_max_size, person_min_top
        self.tracks = []
        self._next = 1

    def update(self, dets, now):
        free = list(range(len(dets)))
        for t in sorted(self.tracks, key=lambda t: -t["hits"]):
            dt = max(1e-3, now - t["t"])
            px, py = t["x"] + t["vx"] * min(dt, 0.5), t["y"] + t["vy"] * min(dt, 0.5)
            best, bd = None, self.gate
            for i in free:
                dd = math.hypot(dets[i]["x"] - px, dets[i]["y"] - py)
                if dd < bd:
                    best, bd = i, dd
            if best is None:
                continue
            free.remove(best)
            d = dets[best]
            a = 0.5
            t["vx"] = (1 - a) * t["vx"] + a * (d["x"] - t["x"]) / dt
            t["vy"] = (1 - a) * t["vy"] + a * (d["y"] - t["y"]) / dt
            t["x"], t["y"], t["t"] = d["x"], d["y"], now
            t["top"] = max(t["top"], d["top"])
            t["size"] = d["size"]
            t["hits"] += 1
            # smoothed position: cluster centroids jump when a cluster splits or merges, and a
            # tall static thing (cupboard, partition) must not count as "moving" (2 Dec)
            t["sx"] += 0.3 * (t["x"] - t["sx"])
            t["sy"] += 0.3 * (t["y"] - t["sy"])
            t["moved"] = max(t["moved"], math.hypot(t["sx"] - t["x0"], t["sy"] - t["y0"]))
            if (t["moved"] >= self.person_move and t["size"] <= self.person_max_size
                    and t["top"] >= self.person_min_top):
                t["person"] = True
        for i in free:
            d = dets[i]
            self.tracks.append({"id": self._next, "x": d["x"], "y": d["y"], "x0": d["x"],
                                "y0": d["y"], "sx": d["x"], "sy": d["y"], "person": False,
                                "vx": 0.0, "vy": 0.0, "t": now, "hits": 1,
                                "top": d["top"], "size": d["size"], "moved": 0.0})
            self._next += 1
        self.tracks = [t for t in self.tracks if now - t["t"] <= self.drop]
        return self.confirmed()

    def confirmed(self):
        out = []
        for t in self.tracks:
            if t["hits"] < self.confirm:
                continue
            person = t["person"]
            out.append({"id": t["id"], "x": round(t["x"], 3), "y": round(t["y"], 3),
                        "vx": round(t["vx"], 3), "vy": round(t["vy"], 3),
                        "kind": "person" if person else "object",
                        "top": round(t["top"], 2), "size": round(t["size"], 2)})
        return out
