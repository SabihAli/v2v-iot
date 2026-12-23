"""Main simulation loop: one trial = one SUMO run in one mode with one seed."""
from __future__ import annotations

import math

import numpy as np

from . import scenarios
from .agent import Agent, Decision
from .comms import Channel
from .config import Config
from .core import footprint, from_sumo
from .metrics import Recorder
from .predict import NONE, Predictor
from .sensing import Sensor

SPEED_MODE_RAW = 32   # all SUMO safety checks off, ignore right of way: Python is in charge


def _start(cfg: Config, net) -> object:
    args = ["-n", str(net), "--step-length", str(cfg.sim.step),
            "--collision.action", "warn", "--collision.check-junctions", "true",
            "--collision.mingap-factor", "0", "--seed", str(cfg.sim.seed),
            "--time-to-teleport", "-1", "--no-step-log", "true", "--no-warnings", "true"]
    if cfg.sim.gui:
        import traci

        from .gui import SETTINGS
        traci.start([scenarios.sumo_bin("sumo-gui"), *args, "--start", "--quit-on-end",
                     "--delay", str(cfg.sim.gui_delay_ms), "--gui-settings-file", str(SETTINGS),
                     "--window-size", "1500,950", "--window-pos", "40,40"])
        return traci
    try:
        import libsumo as conn
    except ImportError:
        import traci as conn
    conn.start([scenarios.sumo_bin("sumo"), *args])
    return conn


def run_trial(cfg: Config, trace: bool = False) -> dict:
    seeds = np.random.SeedSequence(cfg.sim.seed).spawn(4)
    rng_traffic, rng_channel, rng_sensor, rng_radio = (np.random.default_rng(s) for s in seeds)
    dt = cfg.sim.step
    blds = scenarios.buildings(cfg)
    conn = _start(cfg, scenarios.build_net(cfg.scenario.name))
    overlay = None
    try:
        placed = scenarios.spawn(conn, cfg, rng_traffic)
        specs = {s.id: s for s, _, _ in placed}
        conn.simulationStep()                      # insert vehicles
        for vid in conn.vehicle.getIDList():
            conn.vehicle.setSpeedMode(vid, SPEED_MODE_RAW)
            conn.vehicle.setLaneChangeMode(vid, 0)
            conn.vehicle.setSpeed(vid, specs[vid].v0)
        conn.simulationStep()                      # reach cruise speed
        if cfg.sim.gui:
            from .gui import GuiOverlay
            overlay = GuiOverlay(conn, cfg, specs, blds)

        predictor = Predictor(cfg.predict, cfg.policy)
        sensor = Sensor(cfg.sensor, blds, rng_sensor)
        agents = {vid: Agent(s, cfg.mode, cfg, sensor, predictor, rng_radio) for vid, s in specs.items()}
        channel = Channel(cfg.channel, rng_channel, blds) if cfg.mode == "v2v" else None
        rec = Recorder(cfg, specs.values(), predictor)
        crashed: set[str] = set()
        v_prev: dict[str, float] = {}
        rows = []

        while True:
            t = conn.simulation.getTime()
            ids = conn.vehicle.getIDList()
            if t >= cfg.sim.duration or not ids:
                break
            # 1. ground-truth snapshot
            snap = {}
            for vid in ids:
                sp = specs[vid]
                v = conn.vehicle.getSpeed(vid)
                a = (v - v_prev.get(vid, v)) / dt
                v_prev[vid] = v
                snap[vid] = from_sumo(vid, t, conn.vehicle.getPosition(vid), conn.vehicle.getAngle(vid),
                                      v, a, sp.length, sp.width)
            fps = {vid: footprint(s) for vid, s in snap.items()}
            # 2. deliver due V2V packets
            inbox = channel.deliver(t) if channel else {}
            # 3. every agent senses/predicts/decides on the same snapshot
            decisions = {}
            for vid in ids:
                if vid in crashed:
                    decisions[vid] = Decision(-math.inf, NONE)
                    continue
                dec = agents[vid].step(t, snap[vid], snap, fps, inbox.get(vid, []))
                sp = specs[vid]
                if sp.brake_at is not None and t >= sp.brake_at:
                    dec.accel = -sp.brake_decel             # scripted hazard
                decisions[vid] = dec
            # 4. actuate
            for vid, dec in decisions.items():
                v_next = max(0.0, snap[vid].v + dec.accel * dt)
                conn.vehicle.setSpeed(vid, v_next)
            # 5. broadcast
            tx_ids = []
            if channel:
                positions = {vid: (s.x, s.y) for vid, s in snap.items()}
                for vid in ids:
                    pkt = agents[vid].maybe_packet(t, snap[vid])
                    if pkt:
                        channel.send(pkt, positions)
                        tx_ids.append(vid)
            # 6. record
            rec.log(t, snap, decisions)
            if overlay:
                overlay.update(t, snap, decisions, crashed, tx_ids)
                if t < cfg.sim.step * 3:
                    overlay.pause(1.5)                   # let viewers read the title
            if trace:
                rows += [(t, vid, s.x, s.y, s.v, s.a, decisions[vid].level) for vid, s in snap.items()]
            # 7. advance + 8. collisions
            conn.simulationStep()
            for c in conn.simulation.getCollisions():
                rec.collision(t + dt, c.collider, c.victim)
                crashed.update((c.collider, c.victim))

        result = {"scenario": cfg.scenario.name, "mode": cfg.mode, "seed": cfg.sim.seed,
                  **rec.summary(channel)}
        if trace:
            result["trace"] = rows
        if overlay:
            overlay.pause(3.0)                           # hold the final frame
        return result
    finally:
        conn.close()
