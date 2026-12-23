"""Shared vehicle state type and geometry helpers."""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

from shapely.geometry import Polygon


@dataclass(frozen=True)
class VehicleState:
    """A vehicle's kinematic state: ground truth, a sensor detection or a decoded V2V packet.

    (x, y) is the footprint *centre*; heading is in radians, math convention (0 = +x, CCW).
    """
    id: str
    t: float
    x: float
    y: float
    v: float
    a: float
    heading: float
    length: float
    width: float

    @property
    def braking(self) -> bool:
        return self.a < -0.5

    @property
    def hard_braking(self) -> bool:
        return self.a < -4.0

    def direction(self) -> tuple[float, float]:
        return math.cos(self.heading), math.sin(self.heading)

    def front(self) -> tuple[float, float]:
        hx, hy = self.direction()
        return self.x + hx * self.length / 2, self.y + hy * self.length / 2


def from_sumo(vid: str, t: float, front_xy, angle_deg: float, v: float, a: float,
              length: float, width: float) -> VehicleState:
    """SUMO reports the front-bumper position and a compass angle (0 = north, clockwise)."""
    heading = math.radians(90.0 - angle_deg)
    hx, hy = math.cos(heading), math.sin(heading)
    return VehicleState(vid, t, front_xy[0] - hx * length / 2, front_xy[1] - hy * length / 2,
                        v, a, heading, length, width)


def footprint(s: VehicleState) -> Polygon:
    hx, hy = s.direction()
    nx, ny = -hy, hx
    hl, hw = s.length / 2, s.width / 2
    return Polygon([(s.x + sx * hl * hx + sy * hw * nx, s.y + sx * hl * hy + sy * hw * ny)
                    for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))])


def extrapolate(s: VehicleState, t: float) -> VehicleState:
    """Constant-acceleration dead reckoning to time t (speed never goes negative)."""
    dt = t - s.t
    if dt <= 0:
        return s
    v, a = s.v, s.a
    stops = a < 0 and v + a * dt < 0
    tt = (v / -a) if stops else dt
    dist = max(0.0, v * tt + 0.5 * a * tt * tt)
    hx, hy = s.direction()
    return replace(s, t=t, x=s.x + hx * dist, y=s.y + hy * dist,
                   v=0.0 if stops else max(0.0, v + a * dt), a=0.0 if stops else a)
