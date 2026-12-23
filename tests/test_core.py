"""Unit tests for the pure-Python layers, plus a SUMO smoke test of the headline result."""
import math

import numpy as np
import pytest
from shapely.geometry import box

from v2v.comms import Channel, Packet
from v2v.config import ChannelCfg, Config, PolicyCfg, PredictCfg, SensorCfg
from v2v.core import VehicleState, extrapolate, footprint
from v2v.policy import Policy
from v2v.predict import BRAKE, EMERGENCY, NONE, Predictor
from v2v.sensing import Sensor
from v2v.world import TrackTable


def car(vid, x, y, v=10.0, a=0.0, heading=0.0, t=0.0):
    return VehicleState(vid, t, x, y, v, a, heading, 4.5, 1.8)


# --- core ---------------------------------------------------------------
def test_extrapolate_constant_speed():
    s = extrapolate(car("a", 0, 0, v=10), 1.0)
    assert s.x == pytest.approx(10.0) and s.v == pytest.approx(10.0)


def test_extrapolate_stops_and_stays_stopped():
    s = extrapolate(car("a", 0, 0, v=10, a=-5), 5.0)   # stops after 2 s, 10 m
    assert s.x == pytest.approx(10.0) and s.v == 0.0 and s.a == 0.0


# --- prediction ---------------------------------------------------------
def test_rear_end_ttc():
    pred = Predictor(PredictCfg(), PolicyCfg())
    ego = car("ego", 0, 0, v=20)
    lead = car("lead", 30, 0, v=10)                     # gap 25.5 m, closing 10 m/s
    r = pred.assess(ego, lead)
    assert r.ttc == pytest.approx(2.5, abs=0.2)
    assert r.level >= BRAKE


def test_crossing_conflict_detected():
    pred = Predictor(PredictCfg(), PolicyCfg())
    ego = car("ego", -20, 0, v=10)                      # reaches origin in 2 s
    other = car("x", 0, -20, v=10, heading=math.pi / 2)  # also reaches origin in 2 s
    r = pred.assess(ego, other)
    assert math.isfinite(r.ttc) and r.ttc < 2.0
    assert r.level >= BRAKE


def test_follower_from_behind_is_ignored():
    pred = Predictor(PredictCfg(), PolicyCfg())
    ego = car("ego", 0, 0, v=10)
    follower = car("f", -10, 0, v=20)
    assert pred.assess(ego, follower).level == NONE


def test_no_conflict_when_diverging():
    pred = Predictor(PredictCfg(), PolicyCfg())
    r = pred.assess(car("ego", 0, 0, v=10), car("o", 0, 50, v=10, heading=math.pi / 2))
    assert r.level == NONE and math.isinf(r.ttc)


# --- policy -------------------------------------------------------------
def test_policy_delay_and_hysteresis():
    from v2v.predict import Risk
    pol = Policy(PolicyCfg(response_delay=0.1, hold=0.5), max_decel=8.0, dt=0.05)
    emergency = [Risk("x", EMERGENCY, 0.5, 0.0, 1.0, 9.0)]
    lvl, a = pol.decide(emergency, 0.0)
    assert lvl == EMERGENCY and math.isinf(a)           # not at the wheels yet
    pol.decide(emergency, 0.05)
    _, a = pol.decide(emergency, 0.10)
    assert a == -8.0                                    # arrives after 2 steps
    lvl, _ = pol.decide([], 0.3)
    assert lvl == EMERGENCY                             # held by hysteresis
    lvl, _ = pol.decide([], 0.7)
    assert lvl == NONE


# --- world model --------------------------------------------------------
def test_track_table_prefers_fresh_and_expires():
    tt = TrackTable(max_age=1.0)
    tt.ingest([car("a", 0, 0, t=0.0)], "v2v")
    tt.ingest([car("a", 5, 0, t=0.5)], "sensor")
    (s, aoi, src), = tt.tracks_at(0.5)
    assert src == "sensor" and aoi == 0.0
    assert tt.tracks_at(2.0) == []


# --- channel ------------------------------------------------------------
def test_channel_delay_range_and_loss():
    rng = np.random.default_rng(0)
    ch = Channel(ChannelCfg(range=100, delay=0.2, jitter=0.0, loss=0.0), rng)
    ch.send(Packet.from_state(car("a", 0, 0), 1), {"a": (0, 0), "near": (50, 0), "far": (500, 0)})
    assert ch.deliver(0.1) == {}
    out = ch.deliver(0.2)
    assert list(out) == ["near"]

    lossy = Channel(ChannelCfg(loss=0.5, jitter=0.0), np.random.default_rng(1))
    for i in range(2000):
        lossy.send(Packet.from_state(car("a", 0, 0), i), {"b": (10, 0)})
    assert 0.45 < lossy.pdr < 0.55


# --- sensing ------------------------------------------------------------
def test_building_blocks_line_of_sight():
    ego = car("ego", -40, -1.6)
    hidden = car("h", 1.6, -40, heading=math.pi / 2)
    snap = {"ego": ego, "h": hidden}
    fps = {k: footprint(v) for k, v in snap.items()}
    rng = np.random.default_rng(0)
    open_sensor = Sensor(SensorCfg(fov_deg=180), [], rng)
    walled = Sensor(SensorCfg(fov_deg=180), [box(-200, -200, -6, -6)], rng)
    assert [s.id for s in open_sensor.observe(ego, snap, fps)] == ["h"]
    assert walled.observe(ego, snap, fps) == []


def test_vehicle_occludes_vehicle():
    ego, truck, lead = car("ego", 0, 0), VehicleState("t", 0, 20, 0, 10, 0, 0, 12, 2.5), car("l", 40, 0)
    snap = {"ego": ego, "t": truck, "l": lead}
    fps = {k: footprint(v) for k, v in snap.items()}
    seen = {s.id for s in Sensor(SensorCfg(), [], np.random.default_rng(0)).observe(ego, snap, fps)}
    assert seen == {"t"}


# --- end-to-end (needs SUMO) ---------------------------------------------
def test_blind_junction_v2v_beats_local():
    pytest.importorskip("libsumo")
    from v2v.sim import run_trial
    res = {}
    for mode in ("none", "local", "v2v"):
        cfg = Config().update({"mode": mode, "scenario.setback": 6.0, "sim.seed": 3})
        res[mode] = run_trial(cfg)
    assert res["none"]["collided"] == 1
    assert res["v2v"]["collided"] == 0
    assert res["v2v"]["lead_time"] > res["local"]["lead_time"]
