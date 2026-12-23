"""Typed configuration. Every knob in ARCHITECTURE.md lives here with its default."""
from __future__ import annotations

import copy
from dataclasses import asdict, dataclass, field

import yaml


@dataclass
class SimCfg:
    step: float = 0.05          # SUMO step length (s)
    duration: float = 25.0      # simulated seconds per trial
    seed: int = 0
    gui: bool = False
    gui_delay_ms: int = 0
    gui_speed: float = 0.6       # demo playback speed (1.0 = real time)


@dataclass
class ScenarioCfg:
    name: str = "blind_intersection"   # blind_intersection | sudden_braking
    # --- blind intersection ---
    setback: float = 10.0        # building corner distance from junction centre (m): smaller = blinder
    ego_speed: float = 13.9      # m/s (50 km/h)
    violator_speed: float = 13.9
    speed_jitter: float = 1.0    # +/- uniform (m/s)
    arrival_time: float = 12.0   # both vehicles nominally reach the junction at this time (s)
    arrival_jitter: float = 0.4  # +/- uniform offset of the violator (s)
    # --- sudden braking ---
    platoon: list = field(default_factory=lambda: ["car", "car", "truck", "car", "car"])
    cruise_speed: float = 25.0   # m/s (90 km/h)
    headway: float = 0.7         # time gap (s)
    headway_jitter: float = 0.15
    brake_time: float = 5.0      # when the lead brakes (s)
    brake_decel: float = 8.0     # lead braking (m/s^2)


@dataclass
class SensorCfg:
    range: float = 80.0          # forward sensor range (m)
    fov_deg: float = 120.0       # forward field of view
    near_range: float = 10.0     # 360-degree proximity sensing (m)
    occlusion: bool = True
    noise_pos: float = 0.0       # sigma (m)
    noise_speed: float = 0.0     # sigma (m/s)


@dataclass
class ChannelCfg:
    range: float = 300.0         # m
    delay: float = 0.02          # base latency (s)
    jitter: float = 0.01         # + uniform [0, jitter] (s)
    loss: float = 0.0            # Bernoulli packet loss probability
    loss_distance_exp: float = 0.0   # >0: p(d) = p0 + (1-p0)(d/R)^k
    nlos_loss: float = 0.0       # extra loss when buildings block the radio path
    rate_hz: float = 10.0        # broadcast frequency


@dataclass
class WorldCfg:
    max_age: float = 1.0         # drop tracks older than this (s)


@dataclass
class PredictCfg:
    horizon: float = 5.0
    dt: float = 0.1
    margin: float = 0.5          # predicted gap below this = conflict (m)
    stop_buffer: float = 1.0     # stop this far before the conflict (m)


@dataclass
class PolicyCfg:
    warn_ttc: float = 4.0
    brake_ttc: float = 2.5
    emergency_ttc: float = 1.5
    warn_areq: float = 2.0
    brake_areq: float = 4.0
    emergency_areq: float = 6.0
    brake_min: float = 4.0       # minimum decel once BRAKE is active (m/s^2)
    warn_decel: float = 2.0      # gentle pre-braking while WARN is active (0 = warning only)
    hold: float = 0.5            # hysteresis: keep a level this long after risk drops (s)
    response_delay: float = 0.3  # sensing->actuation latency of the safety system (s)


@dataclass
class DriverCfg:
    idm_a: float = 1.5           # comfortable acceleration
    idm_b: float = 2.0           # comfortable deceleration
    idm_T: float = 1.0           # desired time headway
    idm_s0: float = 2.0          # jam distance
    comfort_decel: float = 3.0   # normal driving never brakes harder than this


@dataclass
class MetricsCfg:
    encounter_margin: float = 5.0   # oracle-predicted gap below this = an encounter (m)
    false_window: float = 1.0       # warning is false if oracle sees no risk for this long (s)


@dataclass
class Config:
    mode: str = "v2v"            # none | local | v2v | oracle
    sim: SimCfg = field(default_factory=SimCfg)
    scenario: ScenarioCfg = field(default_factory=ScenarioCfg)
    sensor: SensorCfg = field(default_factory=SensorCfg)
    channel: ChannelCfg = field(default_factory=ChannelCfg)
    world: WorldCfg = field(default_factory=WorldCfg)
    predict: PredictCfg = field(default_factory=PredictCfg)
    policy: PolicyCfg = field(default_factory=PolicyCfg)
    driver: DriverCfg = field(default_factory=DriverCfg)
    metrics: MetricsCfg = field(default_factory=MetricsCfg)

    def set(self, dotted: str, value) -> None:
        """Set a value by dotted path, e.g. cfg.set('channel.loss', 0.3)."""
        obj = self
        *parents, leaf = dotted.split(".")
        for p in parents:
            obj = getattr(obj, p)
        if not hasattr(obj, leaf):
            raise KeyError(f"unknown config key: {dotted}")
        setattr(obj, leaf, value)

    def update(self, overrides: dict) -> "Config":
        """Apply nested or dotted overrides; returns self."""
        for k, v in _flatten(overrides).items():
            self.set(k, v)
        return self

    def copy(self) -> "Config":
        return copy.deepcopy(self)

    def to_dict(self) -> dict:
        return asdict(self)


def _flatten(d: dict, prefix: str = "") -> dict:
    out = {}
    for k, v in d.items():
        key = f"{prefix}{k}"
        if isinstance(v, dict):
            out.update(_flatten(v, key + "."))
        else:
            out[key] = v
    return out


def flat_dict(cfg: Config) -> dict:
    return _flatten(cfg.to_dict())


def load(path: str | None = None, overrides: dict | None = None) -> Config:
    cfg = Config()
    if path:
        with open(path, encoding="utf-8") as f:
            cfg.update(yaml.safe_load(f) or {})
    if overrides:
        cfg.update(overrides)
    return cfg
