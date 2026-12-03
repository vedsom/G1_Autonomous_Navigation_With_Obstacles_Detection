"""Pure-logic tests (no ROS needed): python3 -m pytest tests  OR  python3 tests/test_core.py"""
import math
import os
import struct
import sys
import tempfile
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from g1_autonomy.geometry import (invert_transform, level_rpy_from_normal,  # noqa: E402
                                  make_transform, matrix_to_quaternion, rpy_to_matrix)
from g1_autonomy.obstacle_logic import pointcloud2_to_xyz, speed_scale  # noqa: E402
from g1_autonomy.pcd_io import PCD, read_pcd, write_pcd  # noqa: E402
from g1_autonomy.velocity_limiter import Limits, VelocityLimiter  # noqa: E402


# ---------------------------------------------------------------- limiter
def test_limiter_clamps_and_ramps():
    lim = VelocityLimiter(Limits(max_vx=0.3, acc_xy=0.5, dec_xy=1.0))
    vx, vy, wz = lim.step(5.0, 5.0, 5.0, 0.1)
    assert math.isclose(vx, 0.05) and vy > 0 and wz > 0       # ramp, not jump
    for _ in range(100):
        vx, vy, wz = lim.step(5.0, 5.0, 5.0, 0.1)
    assert math.isclose(vx, 0.3) and math.isclose(vy, 0.2) and math.isclose(wz, 0.5)


def test_limiter_decelerates_faster_and_stops():
    lim = VelocityLimiter(Limits(acc_xy=0.5, dec_xy=1.0))
    lim.vx = 0.3
    vx, _, _ = lim.step(0.0, 0.0, 0.0, 0.1)
    assert math.isclose(vx, 0.2)
    for _ in range(10):
        vx, _, _ = lim.step(0.0, 0.0, 0.0, 0.1)
    assert vx == 0.0


def test_limiter_reversal_uses_decel_then_accel():
    lim = VelocityLimiter(Limits(acc_xy=0.5, dec_xy=1.0))
    lim.vx = 0.2
    vx, _, _ = lim.step(-0.2, 0.0, 0.0, 0.1)
    assert math.isclose(vx, 0.1)          # braking rate while still moving the wrong way


def test_limiter_nan_becomes_zero():
    lim = VelocityLimiter()
    lim.vx = 0.2
    vx, vy, wz = lim.step(float("nan"), 0.0, float("inf"), 0.1)
    assert vx < 0.2 and wz == 0.0


# ---------------------------------------------------------------- geometry
def test_rpy_matrix_orthonormal_and_quaternion():
    r = rpy_to_matrix(0.1, -0.4, 1.2)
    assert np.allclose(r @ r.T, np.eye(3)) and math.isclose(np.linalg.det(r), 1.0)
    qx, qy, qz, qw = matrix_to_quaternion(r)
    assert math.isclose(qx * qx + qy * qy + qz * qz + qw * qw, 1.0)
    # quaternion -> matrix round trip
    q = np.array([qx, qy, qz, qw])
    x, y, z, w = q
    rq = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                   [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                   [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    assert np.allclose(r, rq, atol=1e-9)


def test_quaternion_all_branches():
    for rpy in [(0, 0, 0), (3.0, 0.0, 0.0), (0.0, 3.0, 0.0), (0.0, 0.0, 3.0), (2.5, 1.0, -2.0)]:
        r = rpy_to_matrix(*rpy)
        x, y, z, w = matrix_to_quaternion(r)
        rq = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                       [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                       [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        assert np.allclose(r, rq, atol=1e-9), rpy


def test_invert_transform():
    t = make_transform([0.1, -0.2, 1.2], [0.05, 0.3, 0.7])
    assert np.allclose(t @ invert_transform(t), np.eye(4), atol=1e-12)


def test_level_rpy_maps_normal_to_z():
    rng = np.random.RandomState(1)
    for _ in range(50):
        n = rng.randn(3)
        n[2] = abs(n[2]) + 1.0
        n /= np.linalg.norm(n)
        roll, pitch = level_rpy_from_normal(n)
        assert np.allclose(rpy_to_matrix(roll, pitch, 0.0) @ n, [0, 0, 1], atol=1e-9)


# ---------------------------------------------------------------- guard logic
def _pts(*rows):
    return np.array(rows, dtype=np.float32)


def test_speed_scale_corridor():
    kw = dict(stop_dist=0.5, slow_dist=1.5, half_width=0.4)
    assert speed_scale(_pts([2.0, 0, 0.5]), 0.3, 0, **kw) == 1.0            # beyond slow
    assert speed_scale(_pts([0.4, 0, 0.5]), 0.3, 0, **kw) == 0.0            # inside stop
    assert math.isclose(speed_scale(_pts([1.0, 0, 0.5]), 0.3, 0, **kw), 0.5)
    assert speed_scale(_pts([1.0, 0.8, 0.5]), 0.3, 0, **kw) == 1.0          # beside corridor
    assert speed_scale(_pts([-0.4, 0, 0.5]), 0.3, 0, **kw) == 1.0           # behind
    assert speed_scale(_pts([-0.4, 0, 0.5]), -0.3, 0, **kw) == 0.0          # reversing into it
    assert speed_scale(_pts([0.0, 0.4, 0.5]), 0.0, 0.2, **kw) == 0.0        # sidestep
    assert speed_scale(_pts([0.4, 0, 0.5]), 0.0, 0.0, **kw) == 1.0          # not translating
    assert speed_scale(np.zeros((0, 3), np.float32), 0.3, 0, **kw) == 1.0


def test_stop_hold_keeps_blocking_after_obstacle_vanishes():
    from g1_autonomy.obstacle_logic import StopHold, nearest_in_corridor, scale_from_distance
    assert nearest_in_corridor(_pts([1.2, 0.1, 0.5], [0.9, -0.2, 1.0]), 0.2, 0.0, 1.8, 0.4) \
        == np.float32(0.9)
    assert nearest_in_corridor(_pts([1.2, 0.9, 0.5]), 0.2, 0.0, 1.8, 0.4) is None
    assert scale_from_distance(None, 1.0, 1.8) == 1.0
    assert scale_from_distance(0.9, 1.0, 1.8) == 0.0
    assert math.isclose(scale_from_distance(1.4, 1.0, 1.8), 0.5)
    h = StopHold(stop_dist=1.0, hold=8.0)
    assert h.update(None, 0.0) is False            # nothing seen yet
    assert h.update(1.5, 1.0) is False             # far obstacle: slow down only
    assert h.update(0.95, 2.0) is True             # inside stop distance
    assert h.update(None, 3.0) is True             # vanished into the blind zone: still held
    assert h.update(None, 9.9) is True
    assert h.update(1.6, 9.95) is True             # seen far again, hold not yet expired
    assert h.update(None, 10.1) is False           # 8 s after the last close detection
    assert h.update(0.5, 11.0) is True


class _FakeLoco:
    def __init__(self):
        self.calls = []

    def Move(self, vx, vy, wz):
        self.calls.append(("Move", round(vx, 3), round(vy, 3), round(wz, 3)))
        return 0

    def StopMove(self):
        self.calls.append(("StopMove",))
        return 0


def test_sender_logic_moves_clamps_and_stops_on_silence():
    from g1_autonomy.loco_link import MOVE, STOP, SenderLogic
    t = [0.0]
    loco = _FakeLoco()
    lg = SenderLogic(loco, timeout=0.3, clock=lambda: t[0], sleep=lambda s: None)
    assert lg.on_idle() is False                       # idle and not moving: nothing sent
    lg.on_packet(MOVE, 5.0, -5.0, float("nan"))         # nan -> all zero
    assert loco.calls[-1] == ("Move", 0.0, 0.0, 0.0)
    lg.on_packet(MOVE, 5.0, -5.0, 0.1)                 # clamped to hard limits
    assert loco.calls[-1] == ("Move", 0.6, -0.3, 0.1) and lg.moving
    t[0] = 0.2
    assert lg.on_idle() is False                       # within timeout
    t[0] = 0.5
    assert lg.on_idle() is True                        # bridge silent -> stop sequence
    assert loco.calls[-4:] == [("Move", 0.0, 0.0, 0.0)] * 3 + [("StopMove",)]
    assert lg.moving is False and lg.on_idle() is False
    lg.on_packet(STOP, 0, 0, 0)
    assert loco.calls[-1] == ("StopMove",)


def test_udp_link_end_to_end():
    import socket
    import threading
    import time as _t
    from types import SimpleNamespace
    from g1_autonomy.loco_link import HOST, SenderLogic, UdpBackend, serve
    loco = _FakeLoco()
    logic = SenderLogic(loco, timeout=0.3, sleep=lambda s: None)
    srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    srv.bind((HOST, 0))
    port = srv.getsockname()[1]
    stop = threading.Event()
    th = threading.Thread(target=serve, args=(logic, srv, stop.is_set, lambda m: None, 0.02))
    th.start()
    log = SimpleNamespace(warn=lambda m: None)
    try:
        be = UdpBackend(log, port=port, ack_timeout=1.0)
        for _ in range(5):
            be.move(0.15, 0.0, 0.0, 0.5)
            _t.sleep(0.05)
        assert ("Move", 0.15, 0.0, 0.0) in loco.calls and be.last_code == 0
        be.stop()
        _t.sleep(0.15)
        assert loco.calls[-1] == ("StopMove",)
        # sender gone: the bridge must notice within ack_timeout and raise
        stop.set()
        th.join()
        srv.close()
        be2 = UdpBackend(log, port=port, ack_timeout=0.3)
        be2.move(0.1, 0, 0, 0.5)
        _t.sleep(0.4)
        try:
            be2.move(0.1, 0, 0, 0.5)
            raised = False
        except RuntimeError:
            raised = True
        assert raised
    finally:
        stop.set()
        th.join()


def test_sender_stops_when_bridge_dies_mid_walk():
    import socket
    import threading
    import time as _t
    from g1_autonomy.loco_link import HOST, MOVE, SenderLogic, pack_cmd, serve
    loco = _FakeLoco()
    logic = SenderLogic(loco, timeout=0.3, sleep=lambda s: None)
    srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    srv.bind((HOST, 0))
    port = srv.getsockname()[1]
    stop = threading.Event()
    th = threading.Thread(target=serve, args=(logic, srv, stop.is_set, lambda m: None, 0.02))
    th.start()
    try:
        cli = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        cli.sendto(pack_cmd(MOVE, 1, 0.2, 0, 0), (HOST, port))
        _t.sleep(0.1)
        assert logic.moving
        _t.sleep(0.5)                                   # bridge "died": nothing more sent
        assert logic.moving is False and loco.calls[-1] == ("StopMove",)
    finally:
        stop.set()
        th.join()


def test_corridor_follows_the_curve():
    from g1_autonomy.obstacle_logic import nearest_in_corridor
    ahead = _pts([1.0, 0.0, 0.5])                    # 1 m straight ahead
    # straight command: seen at 1.0 m
    assert math.isclose(nearest_in_corridor(ahead, 0.1, 0.0, 1.8, 0.4), 1.0, rel_tol=1e-6)
    # curving left on a 1 m radius: the path passes 0.41 m from it -> not in the way
    assert nearest_in_corridor(ahead, 0.1, 0.0, 1.8, 0.4, wz=0.1) is None
    # a point ON that left arc, a quarter turn along it: arc length pi/2
    on_arc = _pts([1.0, 1.0, 0.5])
    d = nearest_in_corridor(on_arc, 0.1, 0.0, 1.8, 0.4, wz=0.1)
    assert math.isclose(d, math.pi / 2, rel_tol=1e-3)
    # the same point is not on a right turn
    assert nearest_in_corridor(on_arc, 0.1, 0.0, 1.8, 0.4, wz=-0.1) is None
    # mirror image for a right turn
    assert math.isclose(nearest_in_corridor(_pts([1.0, -1.0, 0.5]), 0.1, 0.0, 1.8, 0.4,
                                            wz=-0.1), math.pi / 2, rel_tol=1e-3)
    # gentle curve (radius 5 m): a point 1.2 m ahead, 0.1 m to the left still counts
    d = nearest_in_corridor(_pts([1.2, 0.1, 0.5]), 0.125, 0.0, 1.8, 0.4, wz=0.025)
    assert d is not None and 1.1 < d < 1.3
    # points behind the robot do not count on a normal turn (1 m radius)
    assert nearest_in_corridor(_pts([-0.5, 0.0, 0.5]), 0.1, 0.0, 1.8, 0.4, wz=0.1) is None
    # but on a very tight turn the body sweeps round, so a close point behind does count
    assert nearest_in_corridor(_pts([-0.5, 0.0, 0.5]), 0.1, 0.0, 1.8, 0.4, wz=0.5) is not None


def test_occupancy_grid_unitree_map_frame():
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        "pt", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools", "pcd_tool.py"))
    pt = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pt)
    # floor at z = -1.25 (Unitree map), a wall at x = 2 from y -1..1, one stray far away
    floor = [[x, y, -1.25] for x in np.arange(-1, 2, 0.05) for y in np.arange(-1, 1, 0.05)]
    wall = [[2.0, y, z] for y in np.arange(-1, 1, 0.05) for z in np.arange(-1.1, 0.3, 0.05)]
    noise = [[1.0, 0.5, -0.8]]                                   # a single point in the room
    stray = [[30.0, 30.0, -1.0]] * 5
    pcd = PCD(np.array(floor + wall + noise + stray, dtype=np.float32))
    grid, lo = pt.occupancy_grid(pcd, 0.05, z_offset=1.25, crop=10.0, min_hits=3)
    h, w = grid.shape

    def cell(x, y):
        return int(grid[h - 1 - int((y - lo[1]) / 0.05), int((x - lo[0]) / 0.05)])
    assert cell(2.0, 0.0) == 0                                   # wall occupied
    assert cell(0.0, 0.0) == 254                                 # floor free
    assert cell(1.0, 0.5) == 254                                 # single noisy point filtered
    assert w * 0.05 < 5 and h * 0.05 < 5                         # stray cropped away
    g1, _ = pt.occupancy_grid(pcd, 0.05, z_offset=1.25, crop=10.0, min_hits=1)
    h1 = g1.shape[0]
    assert int(g1[h1 - 1 - int((0.5 - lo[1]) / 0.05), int((1.0 - lo[0]) / 0.05)]) == 0


def _cam_view(world, h=1.18, pitch_down=50.0, roll=0.0, cam_x=0.05, rng=None):
    """World points (x fwd, y left, z up) -> a nose-down head camera's optical frame."""
    q = world - np.array([cam_x, 0.0, h])
    c0 = np.stack([-q[:, 1], -q[:, 2], q[:, 0]], 1)
    t = math.radians(pitch_down)
    c, s_ = math.cos(t), math.sin(t)
    rx = np.array([[1, 0, 0], [0, c, -s_], [0, s_, c]])
    r = math.radians(roll)
    rz = np.array([[math.cos(r), -math.sin(r), 0], [math.sin(r), math.cos(r), 0], [0, 0, 1]])
    cam = (rz @ (rx @ c0.T)).T
    keep = (cam[:, 2] > 0.2) & (np.abs(np.arctan2(cam[:, 1], cam[:, 2])) < math.radians(29))
    cam = cam[keep]
    if rng is not None:
        cam = cam + rng.randn(*cam.shape) * 0.005
    return cam


def test_depth_floor_tracking_survives_head_sway():
    from g1_autonomy.depth_logic import FloorTracker, obstacle_points, plane_from_mount, to_base
    rng = np.random.RandomState(0)
    floor = np.stack([rng.uniform(0.3, 2.2, 5000), rng.uniform(-1, 1, 5000), np.zeros(5000)], 1)
    box = np.stack([np.full(600, 1.0), rng.uniform(-0.2, 0.2, 600), rng.uniform(0, 0.4, 600)], 1)
    low = np.stack([np.full(250, 0.7), rng.uniform(-0.6, -0.45, 250), rng.uniform(0, 0.1, 250)], 1)
    fallback = plane_from_mount(1.18, 50.0)
    trk = FloorTracker(fallback)
    for k in range(20):
        pitch, roll = 50 + 4 * math.sin(k * 0.7), 2 * math.sin(k * 1.1)
        cam = _cam_view(np.concatenate([floor, box, low]), pitch_down=pitch, roll=roll, rng=rng)
        plane, ok = trk.update(cam[::3], rng=rng)
        assert ok
        obs = obstacle_points(to_base(cam, plane))
        assert ((obs[:, 0] > 1.15) | (obs[:, 1] > 0.3)).sum() == 0      # no false floor obstacles
        front = obs[np.abs(obs[:, 1]) < 0.3]
        assert abs(float(np.median(front[:, 0])) - 1.0) < 0.03          # box at 1.0 m
        assert (obs[:, 1] < -0.4).sum() > 30                            # 10 cm box seen
    assert abs(trk.plane.d - 1.18) < 0.02


def test_depth_fallback_and_body_filter():
    from g1_autonomy.depth_logic import FloorTracker, obstacle_points, plane_from_mount, to_base
    fallback = plane_from_mount(1.18, 50.0)
    trk = FloorTracker(fallback, max_age=2)
    wall = np.stack([np.full(2000, 0.8), np.linspace(-1, 1, 2000), np.linspace(0.3, 1.4, 2000)], 1)
    cam = _cam_view(wall)                       # only a wall in view: no floor to fit
    for _ in range(4):
        plane, ok = trk.update(cam)
        assert not ok
    assert trk.plane is fallback
    base = to_base(cam, plane)
    assert abs(float(np.median(base[:, 0])) - 0.8) < 0.02           # fallback still places it
    legs = np.array([[0.3, 0.1, 0.2], [0.3, -0.2, 0.5], [0.5, 0.0, 0.3]], dtype=np.float32)
    kept = obstacle_points(legs)
    assert len(kept) == 1 and kept[0, 0] == np.float32(0.5)          # own legs/arms ignored


def test_stop_hold_closer_with_depth():
    from g1_autonomy.obstacle_logic import StopHold
    h = StopHold(stop_dist=1.0, hold=8.0)
    assert h.update(0.8, 0.0, stop_dist=0.6, hold=3.0) is False      # 0.8 m is fine with depth
    assert h.update(0.55, 1.0, stop_dist=0.6, hold=3.0) is True
    assert h.update(None, 3.9, stop_dist=0.6, hold=3.0) is True
    assert h.update(None, 4.1, stop_dist=0.6, hold=3.0) is False     # 3 s hold
    assert h.update(0.8, 5.0) is True                                # without depth: 1.0 m rule


def test_speed_margin():
    from g1_autonomy.obstacle_logic import speed_margin
    assert speed_margin(0.6, 0.0, 0.8) == 0.6
    assert abs(speed_margin(0.6, 0.4, 0.8) - 0.92) < 1e-9
    assert abs(speed_margin(1.8, 0.4, 0.8) - 2.12) < 1e-9
    assert speed_margin(0.6, -0.2, 0.8) == 0.6


def test_keep_min_speed():
    from g1_autonomy.obstacle_logic import keep_min_speed
    assert keep_min_speed(0.2, 0.15, 0.12) == 0.12 / 0.15      # raised to 0.12 m/s
    assert keep_min_speed(0.9, 0.15, 0.12) == 0.9               # already above it
    assert keep_min_speed(0.0, 0.15, 0.12) == 0.0               # a stop stays a stop
    assert keep_min_speed(1.0, 0.15, 0.12) == 1.0
    assert keep_min_speed(0.5, 0.10, 0.12) == 0.5               # slow command not sped up


def _fake_pc2(points, extra_field=True):
    """Build a PointCloud2-like object: x y z (+ intensity) float32, point_step 16."""
    fields = [SimpleNamespace(name=n, offset=o, datatype=7, count=1)
              for n, o in (("x", 0), ("y", 4), ("z", 8), ("intensity", 12))]
    data = b"".join(struct.pack("<ffff", *p, 1.0) for p in points)
    return SimpleNamespace(fields=fields, is_bigendian=False, point_step=16,
                           width=len(points), height=1, data=data)


def test_pointcloud2_parse_drops_nan():
    msg = _fake_pc2([(1, 2, 3), (float("nan"), 0, 0), (4, 5, 6)])
    xyz = pointcloud2_to_xyz(msg)
    assert xyz.shape == (2, 3) and np.allclose(xyz[1], [4, 5, 6])


# ---------------------------------------------------------------- slam adapter
def test_yaw_from_tilted_quaternion():
    from g1_autonomy.slam_adapter_logic import yaw_from_quaternion
    for yaw in (-2.5, -0.3, 0.0, 1.0, 3.0):
        r = rpy_to_matrix(0.01, 0.25, yaw)          # sensor pitched 14 deg like the G1 head
        q = matrix_to_quaternion(r)
        assert abs(yaw_from_quaternion(*q) - yaw) < 0.01, yaw


def test_map_points_to_base():
    from g1_autonomy.slam_adapter_logic import crop_local, map_points_to_base
    # robot at (2, 1) facing +y (yaw 90 deg); sensor started 1.25 m above the floor
    pts = _pts([2.0, 3.0, -1.25],     # 2 m ahead, on the floor
               [1.0, 1.0, -0.25],     # 1 m to the right, 1 m above floor
               [2.0, 30.0, 0.0])      # far away
    b = map_points_to_base(pts, 2.0, 1.0, math.pi / 2, 1.25)
    assert np.allclose(b[0], [2.0, 0.0, 0.0], atol=1e-5)
    assert np.allclose(b[1], [0.0, 1.0, 1.0], atol=1e-5)
    assert crop_local(b, 8.0, -0.5, 2.5).shape[0] == 2


def test_matrix_to_rpy_roundtrip():
    from g1_autonomy.geometry import matrix_to_rpy, quaternion_to_matrix
    for rpy in [(0.1, -0.4, 1.2), (3.1, 0.2, -2.0), (-3.0, 0.25, 0.0)]:
        r = rpy_to_matrix(*rpy)
        assert np.allclose(rpy_to_matrix(*matrix_to_rpy(r)), r, atol=1e-9)
        assert np.allclose(quaternion_to_matrix(*matrix_to_quaternion(r)), r, atol=1e-9)


def test_lidar_alignment_recovers_upside_down_mount():
    """Raw scan from an inverted, tilted LiDAR vs sparse SLAM points of the same room."""
    import importlib.util
    from g1_autonomy.calib_logic import align_raw_to_map, apply, voxel_subsample
    spec = importlib.util.spec_from_file_location(
        "mk", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools",
                           "make_test_pcd.py"))
    mk = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mk)
    rng = np.random.RandomState(3)
    room, _ = mk.scene(rng, density=25.0)                 # level frame, floor z = 0
    # SLAM map frame: origin at the sensor start, 1.25 m above the floor
    room_map = room - np.array([0.5, 0.2, 1.25])
    # true raw-LiDAR pose in the map: tilted 14 deg, upside down (roll 180), turned 20 deg
    t_true = make_transform([0.3, -0.1, 0.02], [math.pi, 0.25, 0.35])
    raw = apply(invert_transform(t_true), room_map) + rng.randn(len(room_map), 3) * 0.01
    slam = room_map[rng.choice(len(room_map), 2500, replace=False)] + rng.randn(2500, 3) * 0.01
    # SLAM's body pose: same place, upright, a few cm / degrees off
    t_body = make_transform([0.32, -0.08, 0.0], [0.02, 0.22, 0.33])
    raw_s = voxel_subsample(raw, 0.05, 12000)
    t_est, res, runner = align_raw_to_map(raw_s, slam, t_body)
    assert res < 0.06, res          # floor set by point spacing, not by misalignment
    assert runner > 2 * res, (res, runner)
    assert np.allclose(t_est[:3, 3], t_true[:3, 3], atol=0.03), t_est[:3, 3]
    assert np.allclose(t_est[:3, :3], t_true[:3, :3], atol=0.02)


# ---------------------------------------------------------------- pcd io
def test_pcd_roundtrip_binary_and_ascii():
    rng = np.random.RandomState(0)
    xyz = rng.randn(500, 3).astype(np.float32)
    inten = rng.rand(500).astype(np.float32)
    with tempfile.TemporaryDirectory() as d:
        for binary in (True, False):
            p = os.path.join(d, "t_%s.pcd" % binary)
            write_pcd(p, PCD(xyz, inten), binary=binary)
            back = read_pcd(p)
            assert len(back) == 500
            assert np.allclose(back.xyz, xyz, atol=1e-4)
            assert np.allclose(back.intensity, inten, atol=1e-4)


def test_pcd_reads_pcl_style_padding_fields_and_nan():
    # PCL-style header with extra uint8 field and a NaN point, binary
    n = 3
    hdr = ("VERSION .7\nFIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
           "WIDTH 3\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 3\nDATA binary\n")
    body = struct.pack("<ffff", 1, 2, 3, 0) + struct.pack("<ffff", float("nan"), 0, 0, 0) \
        + struct.pack("<ffff", 4, 5, 6, 0)
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "pcl.pcd")
        with open(p, "wb") as f:
            f.write(hdr.encode() + body)
        pcd = read_pcd(p)
        assert len(pcd) == 2 and pcd.intensity is None


def _person_points(x, y, top=1.35, n=60, seed=0):
    import numpy as np
    rng = np.random.default_rng(seed)
    a = rng.uniform(0, 6.283, n)
    return np.stack([x + 0.18 * np.cos(a), y + 0.18 * np.sin(a), rng.uniform(0.3, top, n)], axis=1)


def test_people_detect_and_static_filter():
    import numpy as np
    from g1_autonomy.people_logic import StaticMask, detect
    wall = np.stack([np.full(200, 3.0), np.linspace(-2, 2, 200), np.linspace(0.3, 2.0, 200)], axis=1)
    pts = np.concatenate([_person_points(1.5, 0.5), wall])
    dets = detect(pts, (0.0, 0.0))
    assert len(dets) == 1 and abs(dets[0]["x"] - 1.5) < 0.1   # wall too long to be a person
    w = h = 100; res = 0.05; data = np.zeros((h, w), np.int8)
    c = int((1.5 + 2.5) / res); r = int((0.5 + 2.5) / res); data[r - 4:r + 5, c - 4:c + 5] = 100
    mask = StaticMask(data.ravel(), w, h, res, -2.5, -2.5)
    assert detect(_person_points(1.5, 0.5), (0.0, 0.0), mask) == []      # in the saved map
    assert detect(_person_points(0.2, 0.1), (0.0, 0.0)) == []            # the robot itself
    assert detect(np.zeros((0, 3)), (0.0, 0.0)) == []


def test_people_tracker_ids_motion_and_drop():
    import numpy as np
    from g1_autonomy.people_logic import Tracker, detect
    tr = Tracker()
    out = []
    for k in range(15):  # person walking +x at 0.5 m/s, sampled at 5 Hz
        out = tr.update(detect(_person_points(1.0 + 0.1 * k, 1.0, seed=k), (0, 0)), k * 0.2)
    assert len(out) == 1 and out[0]["kind"] == "person" and abs(out[0]["vx"] - 0.5) < 0.2
    pid = out[0]["id"]
    still = Tracker()
    for k in range(5):   # stool-like: still, 1.1 m tall -> object
        o2 = still.update(detect(_person_points(2.0, -1.0, top=1.1, seed=k), (0, 0)), k * 0.2)
    assert len(o2) == 1 and o2[0]["kind"] == "object"
    assert tr.update([], 2.8 + 1.6) == [] and pid == 1
    tall = Tracker()
    for k in range(30):  # tall static thing whose centroid jumps +-0.25 m: stays an object
        o3 = tall.update(detect(_person_points(2.0 + 0.25 * (-1) ** k, 1.0, top=1.9, seed=k), (0, 0)), k * 0.2)
    assert len(o3) == 1 and o3[0]["kind"] == "object"


def test_dashboard_state_and_packing():
    import json, struct
    import numpy as np
    from g1_autonomy.dashboard_web import DashboardState, floor_height, pack_xyz, voxel_downsample
    st = DashboardState()
    st.set_pose(0.0, 0.0, 0.0, 100.0)
    st.set_pose(0.04, 0.0, 0.0, 100.1)
    st.set_pose(0.10, 0.0, 0.0, 100.2)
    st.set_guard("stop", 0.0)
    st.set_armed(True)
    js = json.loads(st.state_json())
    assert js["pose"]["x"] == 0.1 and len(js["trail"]) >= 2 and js["armed"] is True
    assert any("STOP" in e[1] for e in js["events"]) and js["speed"] > 0
    st.lidar = np.ones((5, 3), np.float32)
    b = st.cloud_bytes()
    assert struct.unpack("<II", b[:8]) == (5, 0) and len(b) == 8 + 5 * 12
    assert len(pack_xyz(np.zeros((3, 3)))) == 4 + 36
    pts = np.random.default_rng(1).uniform(0, 1, (5000, 3))
    assert len(voxel_downsample(pts, 0.5, 10**6)) <= 8 and len(voxel_downsample(pts, 0, 100)) == 100
    z = np.concatenate([np.full(5000, -1.25), np.random.default_rng(2).uniform(-1.2, 1.5, 3000)])
    assert abs(floor_height(z) + 1.25) < 0.03


if __name__ == "__main__":
    tests = [(k, v) for k, v in sorted(globals().items()) if k.startswith("test_")]
    for name, fn in tests:
        fn()
        print("ok  ", name)
    print("%d tests passed" % len(tests))
