"""A vehicle agent: Sense -> Exchange -> Predict -> Act."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .comms import Packet
from .config import Config
from .core import VehicleState
from .policy import Policy, find_leader, idm
from .predict import NONE, Predictor, Risk
from .sensing import Sensor
from .world import TrackTable

MODES = ("none", "local", "v2v", "oracle")


@dataclass
class VehicleSpec:
    id: str
    vtype: str
    length: float
    width: float
    v0: float                    # desired cruise speed
    max_decel: float
    equipped: bool               # runs the collision-avoidance system
    color: tuple = (200, 200, 200, 255)
    brake_at: float | None = None   # scripted hard braking (sudden-braking lead)
    brake_decel: float = 0.0


@dataclass
class Decision:
    accel: float
    level: int
    risks: list[Risk] = field(default_factory=list)
    safety_accel: float = math.inf     # delayed safety command actually applied (inf = none)
    n_tracks: int = 0


class Agent:
    def __init__(self, spec: VehicleSpec, mode: str, cfg: Config, sensor: Sensor,
                 predictor: Predictor, rng: np.random.Generator):
        assert mode in MODES, mode
        self.spec = spec
        self.id = spec.id
        self.mode = mode if spec.equipped else "none"
        self.cfg = cfg
        self.sensor = sensor
        self.predictor = predictor
        self.tracks = TrackTable(cfg.world.max_age)
        self.policy = Policy(cfg.policy, spec.max_decel, cfg.sim.step)
        self.period = 1.0 / cfg.channel.rate_hz
        self.next_tx = float(rng.uniform(0, self.period))   # random phase so radios don't sync
        self.seq = 0

    # --- Sense + Exchange ---
    def perceive(self, t: float, own: VehicleState, snap, footprints, inbox: list[Packet]):
        if self.mode == "oracle":
            return [(s, 0.0, "oracle") for vid, s in snap.items() if vid != self.id]
        self.tracks.ingest(self.sensor.observe(own, snap, footprints), "sensor")
        if self.mode == "v2v":
            self.tracks.ingest([p.to_state() for p in inbox], "v2v")
        return self.tracks.tracks_at(t)

    # --- Predict + Act ---
    def step(self, t: float, own: VehicleState, snap, footprints, inbox) -> Decision:
        tracks = self.perceive(t, own, snap, footprints, inbox)
        a_drv = idm(own, self.spec.v0, find_leader(own, tracks), self.cfg.driver)
        if self.mode == "none":
            return Decision(a_drv, NONE, [], math.inf, len(tracks))
        risks = [self.predictor.assess(own, s, aoi, src) for s, aoi, src in tracks]
        level, a_safe = self.policy.decide(risks, t)
        accel = max(-self.spec.max_decel, min(a_drv, a_safe))
        return Decision(accel, level, risks, a_safe, len(tracks))

    def maybe_packet(self, t: float, own: VehicleState) -> Packet | None:
        if t + 1e-9 < self.next_tx:
            return None
        self.next_tx += self.period
        self.seq += 1
        return Packet.from_state(own, self.seq)
