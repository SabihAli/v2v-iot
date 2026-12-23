"""Trajectory prediction and conflict assessment (TTC, minimum separation, required deceleration)."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .config import PolicyCfg, PredictCfg
from .core import VehicleState

NONE, WARN, BRAKE, EMERGENCY = 0, 1, 2, 3
LEVEL_NAMES = ["none", "warn", "brake", "emergency"]
V_MAX = 40.0


def _circles(length: float, width: float):
    """Cover an L x W rectangle with n circles along its axis."""
    n = max(1, math.ceil(length / width))
    spacing = length / n
    offsets = (np.arange(n) + 0.5) * spacing - length / 2
    return offsets, math.hypot(width / 2, spacing / 2)


def path(s: VehicleState, taus: np.ndarray):
    """Constant-acceleration motion along the current heading; returns centres and distance travelled."""
    v, a = s.v, s.a
    if a < 0:
        tt = np.minimum(taus, v / -a if v > 0 else 0.0)
        dist = v * tt + 0.5 * a * tt ** 2
    elif a > 0:
        t_cap = max(0.0, (V_MAX - v) / a)
        tt = np.minimum(taus, t_cap)
        dist = v * tt + 0.5 * a * tt ** 2 + (v + a * tt) * (taus - tt)
    else:
        dist = v * taus
    hx, hy = s.direction()
    return s.x + hx * dist, s.y + hy * dist, dist


def separation(e: VehicleState, o: VehicleState, taus: np.ndarray):
    """Predicted footprint gap d(tau) between two vehicles (negative = overlap)."""
    ex, ey, edist = path(e, taus)
    ox, oy, _ = path(o, taus)
    eoff, er = _circles(e.length, e.width)
    ooff, orr = _circles(o.length, o.width)
    ehx, ehy = e.direction()
    ohx, ohy = o.direction()
    ecx = ex[:, None] + eoff[None, :] * ehx
    ecy = ey[:, None] + eoff[None, :] * ehy
    ocx = ox[:, None] + ooff[None, :] * ohx
    ocy = oy[:, None] + ooff[None, :] * ohy
    dx = ecx[:, :, None] - ocx[:, None, :]
    dy = ecy[:, :, None] - ocy[:, None, :]
    d = np.sqrt(dx * dx + dy * dy).min(axis=(1, 2)) - er - orr
    return d, ex, ey, ox, oy, edist


@dataclass
class Risk:
    other: str
    level: int
    ttc: float
    d_min: float
    gap0: float          # current gap (tau = 0)
    a_req: float
    aoi: float = 0.0
    source: str = ""


class Predictor:
    def __init__(self, pcfg: PredictCfg, polcfg: PolicyCfg):
        self.p = pcfg
        self.pol = polcfg
        self.taus = np.arange(0.0, pcfg.horizon + 1e-9, pcfg.dt)

    def classify(self, ttc: float, a_req: float) -> int:
        c = self.pol
        if ttc < c.emergency_ttc or a_req > c.emergency_areq:
            return EMERGENCY
        if ttc < c.brake_ttc or a_req > c.brake_areq:
            return BRAKE
        if ttc < c.warn_ttc or a_req > c.warn_areq:
            return WARN
        return NONE

    def assess(self, ego: VehicleState, other: VehicleState, aoi: float = 0.0, source: str = "") -> Risk:
        d, ex, ey, ox, oy, edist = separation(ego, other, self.taus)
        d_min = float(d.min())
        hit = np.flatnonzero(d < self.p.margin)
        if hit.size == 0:
            return Risk(other.id, NONE, math.inf, d_min, float(d[0]), 0.0, aoi, source)
        k = int(hit[0])
        ttc = float(self.taus[k])
        # Ignore a same-direction vehicle closing from behind (braking cannot fix a rear-end hit);
        # react to everything else, including crossing traffic.
        hx, hy = ego.direction()
        lon = (ox[k] - ex[k]) * hx + (oy[k] - ey[k]) * hy
        same_dir = math.cos(other.heading - ego.heading) > 0.7
        if same_dir and lon <= 0:
            return Risk(other.id, NONE, ttc, d_min, float(d[0]), 0.0, aoi, source)
        s = float(edist[k]) - self.p.stop_buffer
        a_req = ego.v ** 2 / (2 * max(s, 0.1)) if ego.v > 0.5 else 0.0
        return Risk(other.id, self.classify(ttc, a_req), ttc, d_min, float(d[0]), a_req, aoi, source)
