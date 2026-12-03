"""Local link between cmd_vel_bridge (ROS) and loco_sender (Unitree SDK, no ROS).

ROS 2 Foxy and unitree_sdk2py load different versions of the CycloneDDS library, which
cannot live in one process. So the SDK runs in its own process and the bridge sends it
velocities over UDP on 127.0.0.1. Pure Python, no ROS and no SDK imports here.

Packet bridge -> sender: struct "<BIfff" = kind, seq, vx, vy, wz   (kind 1 = move, 2 = stop)
Packet sender -> bridge: struct "<Ii"    = seq, return code of the SDK call
"""
import math
import struct
import time

HOST = "127.0.0.1"
PORT = 47011
MOVE, STOP = 1, 2
_CMD = struct.Struct("<BIfff")
_ACK = struct.Struct("<Ii")

# hard limits applied by the sender whatever the bridge sends (defence in depth)
LIMIT_VX, LIMIT_VY, LIMIT_WZ = 0.60, 0.30, 0.80


def pack_cmd(kind, seq, vx=0.0, vy=0.0, wz=0.0):
    return _CMD.pack(kind, seq & 0xFFFFFFFF, vx, vy, wz)


def unpack_cmd(data):
    if len(data) != _CMD.size:
        return None
    kind, seq, vx, vy, wz = _CMD.unpack(data)
    if kind not in (MOVE, STOP):
        return None
    return kind, seq, vx, vy, wz


def pack_ack(seq, code):
    return _ACK.pack(seq & 0xFFFFFFFF, int(code))


def unpack_ack(data):
    if len(data) != _ACK.size:
        return None
    return _ACK.unpack(data)


def clamp_velocity(vx, vy, wz):
    if not all(math.isfinite(v) for v in (vx, vy, wz)):
        return 0.0, 0.0, 0.0
    c = lambda v, lim: max(-lim, min(lim, v))  # noqa: E731
    return c(vx, LIMIT_VX), c(vy, LIMIT_VY), c(wz, LIMIT_WZ)


class SenderLogic:
    """What loco_sender does with packets and silence. `client` is a LocoClient (or a fake)."""

    def __init__(self, client, timeout=0.3, clock=time.monotonic, sleep=time.sleep):
        self.client = client
        self.timeout = timeout
        self.clock = clock
        self.sleep = sleep
        self.moving = False
        self._last = None

    def _stop(self):
        for _ in range(3):
            self.client.Move(0.0, 0.0, 0.0)
            self.sleep(0.05)
        code = self.client.StopMove() if hasattr(self.client, "StopMove") else 0
        self.moving = False
        return code

    def on_packet(self, kind, vx, vy, wz):
        """Returns the SDK return code to acknowledge."""
        self._last = self.clock()
        if kind == STOP:
            return self._stop() or 0
        vx, vy, wz = clamp_velocity(vx, vy, wz)
        code = self.client.Move(vx, vy, wz)
        self.moving = any(abs(v) > 1e-4 for v in (vx, vy, wz))
        return code or 0

    def on_idle(self):
        """Call regularly. Stops the robot if moving and the bridge went silent."""
        if self.moving and (self._last is None or self.clock() - self._last > self.timeout):
            self._stop()
            return True
        return False


def serve(logic, sock, should_stop, log=print, poll=0.05):
    """loco_sender's main loop on an already-bound UDP socket (testable without the SDK)."""
    sock.settimeout(poll)
    while not should_stop():
        try:
            data, addr = sock.recvfrom(64)
        except OSError:            # timeout, or a refused-port notice: just check for silence
            if logic.on_idle():
                log("bridge went silent while moving: stop sent")
            continue
        pkt = unpack_cmd(data)
        if pkt is None:
            continue
        kind, seq, vx, vy, wz = pkt
        try:
            code = logic.on_packet(kind, vx, vy, wz)
        except Exception as exc:   # SDK call failed: report it, try to stop
            log("SDK call failed: %r" % (exc,))
            code = -1
            try:
                logic._stop()
            except Exception:
                pass
        try:
            sock.sendto(pack_ack(seq, code), addr)
        except OSError:
            pass


class UdpBackend:
    """Bridge side: sends velocities to loco_sender and watches its replies.

    move() raises RuntimeError when loco_sender has not answered for `ack_timeout` seconds,
    which makes cmd_vel_bridge disarm.
    """

    def __init__(self, logger, port=PORT, ack_timeout=1.0, clock=time.monotonic):
        import socket
        self._log = logger
        self._addr = (HOST, port)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setblocking(False)
        self.ack_timeout = ack_timeout
        self.clock = clock
        self._seq = 0
        self.reset()

    def reset(self):
        self._first_send = None
        self._last_ack = None
        self.last_code = None

    def _drain(self):
        while True:
            try:
                data = self._sock.recv(64)
            except OSError:        # nothing waiting, or port not open yet
                return
            ack = unpack_ack(data)
            if ack is not None:
                self._last_ack = self.clock()
                self.last_code = ack[1]

    def _send(self, kind, vx=0.0, vy=0.0, wz=0.0):
        self._seq += 1
        try:
            self._sock.sendto(pack_cmd(kind, self._seq, vx, vy, wz), self._addr)
        except OSError:
            pass

    def move(self, vx, vy, wz, duration):
        self._drain()
        now = self.clock()
        if self._first_send is None:
            self._first_send = now
        ref = self._last_ack if self._last_ack is not None else self._first_send
        if now - ref > self.ack_timeout:
            raise RuntimeError("no reply from loco_sender for %.1f s (is it running? see its "
                               "log lines)" % (now - ref))
        self._send(MOVE, vx, vy, wz)
        return self.last_code

    def stop(self):
        for _ in range(3):
            self._send(STOP)
        self.reset()
        return 0

    def start(self):
        self._log.warn("auto_start is not supported with the unitree backend; "
                       "put the robot in walking mode with the remote")
        return 0
