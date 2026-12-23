"""Onboard sensor model: range, field of view and line-of-sight occlusion."""
from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import shapely
from shapely.geometry import LineString

from .config import SensorCfg
from .core import VehicleState


class Sensor:
    def __init__(self, cfg: SensorCfg, buildings, rng: np.random.Generator):
        self.cfg = cfg
        self.buildings = list(buildings)
        self.rng = rng
        self.half_fov = math.radians(cfg.fov_deg) / 2

    def observe(self, ego: VehicleState, snap: dict[str, VehicleState], footprints: dict) -> list[VehicleState]:
        c = self.cfg
        fx, fy = ego.front()
        out = []
        for oid, s in snap.items():
            if oid == ego.id:
                continue
            dx, dy = s.x - fx, s.y - fy
            dist = math.hypot(dx, dy)
            if dist > c.range:
                continue
            if dist > c.near_range:
                bearing = (math.atan2(dy, dx) - ego.heading + math.pi) % (2 * math.pi) - math.pi
                if abs(bearing) > self.half_fov:
                    continue
                if c.occlusion and not self._visible((fx, fy), ego.id, s, footprints):
                    continue
            out.append(self._noisy(s))
        return out

    def _visible(self, origin, ego_id: str, target: VehicleState, footprints: dict) -> bool:
        obstacles = self.buildings + [fp for vid, fp in footprints.items() if vid not in (ego_id, target.id)]
        if not obstacles:
            return True
        corners = list(footprints[target.id].exterior.coords)[:4] + [(target.x, target.y)]
        for p in corners:
            if not shapely.intersects(LineString([origin, p]), obstacles).any():
                return True
        return False

    def _noisy(self, s: VehicleState) -> VehicleState:
        c = self.cfg
        if c.noise_pos <= 0 and c.noise_speed <= 0:
            return s
        r = self.rng
        return replace(s, x=s.x + r.normal(0, c.noise_pos), y=s.y + r.normal(0, c.noise_pos),
                       v=max(0.0, s.v + r.normal(0, c.noise_speed)))
