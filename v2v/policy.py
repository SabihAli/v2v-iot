"""Decision layer: risk levels with hysteresis + actuation delay, and the IDM driver model."""
from __future__ import annotations

import math
from collections import deque

from .config import DriverCfg, PolicyCfg
from .core import VehicleState
from .predict import BRAKE, EMERGENCY, NONE, WARN, Risk


class Policy:
    """Turns per-target risks into one safety deceleration command.

    - Hysteresis: a level is held for `hold` seconds after the risk drops (no brake flicker).
    - Response delay: the command reaches the brakes `response_delay` seconds later.
    """

    def __init__(self, cfg: PolicyCfg, max_decel: float, dt: float):
        self.cfg = cfg
        self.max_decel = max_decel
        self.level = NONE
        self.hold_until = -math.inf
        k = max(0, round(cfg.response_delay / dt))
        self._line: deque = deque([math.inf] * k, maxlen=k + 1)

    def decide(self, risks: list[Risk], t: float) -> tuple[int, float]:
        raw = max((r.level for r in risks), default=NONE)
        if raw >= self.level:
            self.level = raw
            if raw > NONE:
                self.hold_until = t + self.cfg.hold
        elif t >= self.hold_until:
            self.level = raw
            if raw > NONE:
                self.hold_until = t + self.cfg.hold

        if self.level == EMERGENCY:
            cmd = -self.max_decel
        elif self.level == BRAKE:
            a_req = max((r.a_req for r in risks if r.level >= BRAKE), default=0.0)
            cmd = -min(self.max_decel, max(self.cfg.brake_min, 1.2 * a_req))
        elif self.level == WARN and self.cfg.warn_decel > 0:
            cmd = -self.cfg.warn_decel   # pre-brake: lift off and brake gently while warned
        else:
            cmd = math.inf          # no constraint
        self._line.append(cmd)
        return self.level, self._line[0]


def find_leader(ego: VehicleState, tracks) -> tuple[float, float] | None:
    """Nearest vehicle ahead in our lane (same direction, small lateral offset): (gap, speed)."""
    hx, hy = ego.direction()
    best = None
    for s, _aoi, _src in tracks:
        dx, dy = s.x - ego.x, s.y - ego.y
        lon = dx * hx + dy * hy
        lat = -dx * hy + dy * hx
        if lon <= 0 or abs(lat) > 2.0:
            continue
        if math.cos(s.heading - ego.heading) < 0.85:
            continue
        gap = lon - (ego.length + s.length) / 2
        if best is None or gap < best[0]:
            best = (gap, s.v)
    return best


def idm(ego: VehicleState, v0: float, leader, cfg: DriverCfg) -> float:
    """Intelligent Driver Model, clipped to comfortable braking (emergencies are the safety system's job)."""
    v = ego.v
    acc = cfg.idm_a * (1 - (v / max(v0, 0.1)) ** 4)
    if leader is not None:
        gap, v_lead = leader
        s_star = cfg.idm_s0 + max(0.0, v * cfg.idm_T + v * (v - v_lead) / (2 * math.sqrt(cfg.idm_a * cfg.idm_b)))
        acc -= cfg.idm_a * (s_star / max(gap, 0.1)) ** 2
    return max(-cfg.comfort_decel, min(cfg.idm_a, acc))
