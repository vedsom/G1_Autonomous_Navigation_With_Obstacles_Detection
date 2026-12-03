"""Velocity clamp + acceleration limiter for the humanoid. Pure Python, unit-testable."""
import math
from dataclasses import dataclass


@dataclass
class Limits:
    max_vx: float = 0.40       # m/s forward
    min_vx: float = -0.20      # m/s backward (negative)
    max_vy: float = 0.20       # m/s sideways (symmetric)
    max_wz: float = 0.50       # rad/s (symmetric)
    acc_xy: float = 0.50       # m/s^2 speeding up
    dec_xy: float = 1.00       # m/s^2 slowing down
    acc_wz: float = 1.00       # rad/s^2
    dec_wz: float = 2.00       # rad/s^2


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _slew(cur, tgt, acc, dec, dt):
    """Move `cur` toward `tgt` without exceeding acc (speeding up) / dec (slowing down)."""
    speeding_up = abs(tgt) > abs(cur) and (tgt * cur >= 0.0)
    rate = acc if speeding_up else dec
    step = rate * dt
    delta = tgt - cur
    if abs(delta) <= step:
        return tgt
    return cur + math.copysign(step, delta)


class VelocityLimiter:
    def __init__(self, limits=None):
        self.limits = limits or Limits()
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0

    def reset(self):
        self.vx = self.vy = self.wz = 0.0

    def step(self, tvx, tvy, twz, dt):
        """Return the (vx, vy, wz) to send this tick. Non-finite targets become 0."""
        lim = self.limits
        if not all(math.isfinite(v) for v in (tvx, tvy, twz)):
            tvx = tvy = twz = 0.0
        tvx = _clamp(tvx, lim.min_vx, lim.max_vx)
        tvy = _clamp(tvy, -lim.max_vy, lim.max_vy)
        twz = _clamp(twz, -lim.max_wz, lim.max_wz)
        dt = max(0.0, dt)
        self.vx = _slew(self.vx, tvx, lim.acc_xy, lim.dec_xy, dt)
        self.vy = _slew(self.vy, tvy, lim.acc_xy, lim.dec_xy, dt)
        self.wz = _slew(self.wz, twz, lim.acc_wz, lim.dec_wz, dt)
        return self.vx, self.vy, self.wz
