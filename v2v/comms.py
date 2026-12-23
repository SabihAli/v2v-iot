"""V2V packets and the broadcast channel model (range, delay, jitter, loss, NLOS)."""
from __future__ import annotations

import heapq
import itertools
import math
from collections import defaultdict
from dataclasses import dataclass

import numpy as np
import shapely
from shapely.geometry import LineString

from .config import ChannelCfg
from .core import VehicleState


@dataclass(frozen=True)
class Packet:
    """Compact BSM/CAM-style safety message (~60 bytes on the wire)."""
    sender: str
    seq: int
    t_gen: float
    x: float
    y: float
    heading: float
    v: float
    a: float
    length: float
    width: float
    braking: bool
    hard_brake: bool

    @classmethod
    def from_state(cls, s: VehicleState, seq: int) -> "Packet":
        return cls(s.id, seq, s.t, s.x, s.y, s.heading, s.v, s.a, s.length, s.width,
                   s.braking, s.hard_braking)

    def to_state(self) -> VehicleState:
        return VehicleState(self.sender, self.t_gen, self.x, self.y, self.v, self.a,
                            self.heading, self.length, self.width)


class Channel:
    def __init__(self, cfg: ChannelCfg, rng: np.random.Generator, buildings=()):
        self.cfg = cfg
        self.rng = rng
        self.buildings = list(buildings)
        self._heap: list = []
        self._ctr = itertools.count()
        self.sent = self.attempts = self.delivered = self.lost = 0

    def _loss_prob(self, d: float, sx: float, sy: float, rx: float, ry: float) -> float:
        c = self.cfg
        p = c.loss
        if c.loss_distance_exp > 0:
            p = p + (1 - p) * (d / c.range) ** c.loss_distance_exp
        if c.nlos_loss > 0 and self.buildings:
            if shapely.intersects(LineString([(sx, sy), (rx, ry)]), self.buildings).any():
                p = 1 - (1 - p) * (1 - c.nlos_loss)
        return p

    def send(self, pkt: Packet, positions: dict[str, tuple[float, float]]) -> None:
        """Broadcast pkt to every vehicle within range (positions = receiver centres at send time)."""
        self.sent += 1
        for rid, (rx, ry) in positions.items():
            if rid == pkt.sender:
                continue
            d = math.hypot(rx - pkt.x, ry - pkt.y)
            if d > self.cfg.range:
                continue
            self.attempts += 1
            if self.rng.random() < self._loss_prob(d, pkt.x, pkt.y, rx, ry):
                self.lost += 1
                continue
            t_rx = pkt.t_gen + self.cfg.delay + self.rng.uniform(0, self.cfg.jitter)
            heapq.heappush(self._heap, (t_rx, next(self._ctr), rid, pkt))

    def deliver(self, t: float) -> dict[str, list[Packet]]:
        out: dict[str, list[Packet]] = defaultdict(list)
        while self._heap and self._heap[0][0] <= t + 1e-9:
            _, _, rid, pkt = heapq.heappop(self._heap)
            out[rid].append(pkt)
            self.delivered += 1
        return out

    @property
    def pdr(self) -> float:
        """Packet delivery ratio: share of in-range transmissions not lost (in-flight ones count as delivered)."""
        return 1 - self.lost / self.attempts if self.attempts else float("nan")
