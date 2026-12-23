"""Scenario definitions: SUMO network building, building polygons and vehicle spawning."""
from __future__ import annotations

import os
import subprocess
from pathlib import Path

import numpy as np
from shapely.geometry import Polygon, box

from .agent import VehicleSpec
from .config import Config

ROOT = Path(__file__).resolve().parent.parent
SCEN_DIR = ROOT / "scenarios"

VTYPES = {   # length, width, max braking (m/s^2), GUI colour
    "car": (4.5, 1.8, 8.0, (60, 140, 255, 255)),
    "truck": (12.0, 2.5, 6.0, (150, 150, 150, 255)),
}

NETS = {
    "blind_intersection": {
        "nodes": [("c", 0, 0, "priority"), ("w", -300, 0, "dead_end"), ("e", 300, 0, "dead_end"),
                  ("s", 0, -300, "dead_end"), ("n", 0, 300, "dead_end")],
        # id, from, to, priority  (main road W->E has priority over S->N)
        "edges": [("w2c", "w", "c", 3), ("c2e", "c", "e", 3), ("s2c", "s", "c", 1), ("c2n", "c", "n", 1)],
        "speed": 20.0,
    },
    "sudden_braking": {
        "nodes": [("a", 0, 0, "dead_end"), ("b", 3000, 0, "dead_end")],
        "edges": [("ab", "a", "b", 1)],
        "speed": 40.0,
    },
}


def sumo_bin(name: str) -> str:
    try:
        import sumo
        exe = Path(sumo.SUMO_HOME) / "bin" / (name + (".exe" if os.name == "nt" else ""))
        if exe.exists():
            return str(exe)
    except ImportError:
        pass
    return name


def net_path(name: str) -> Path:
    return SCEN_DIR / name / f"{name}.net.xml"


def build_net(name: str, force: bool = False) -> Path:
    """Write plain-XML nodes/edges and run netconvert (cached)."""
    out = net_path(name)
    if out.exists() and not force:
        return out
    spec = NETS[name]
    d = out.parent
    d.mkdir(parents=True, exist_ok=True)
    nod = d / f"{name}.nod.xml"
    edg = d / f"{name}.edg.xml"
    nod.write_text("<nodes>\n" + "".join(
        f'  <node id="{i}" x="{x}" y="{y}" type="{t}"/>\n' for i, x, y, t in spec["nodes"]) + "</nodes>\n")
    edg.write_text("<edges>\n" + "".join(
        f'  <edge id="{i}" from="{f}" to="{to}" priority="{p}" numLanes="1" speed="{spec["speed"]}"/>\n'
        for i, f, to, p in spec["edges"]) + "</edges>\n")
    subprocess.run([sumo_bin("netconvert"), "-n", str(nod), "-e", str(edg), "-o", str(out),
                    "--no-turnarounds", "true", "--junctions.corner-detail", "5",
                    "--offset.disable-normalization", "true"],   # keep our coordinates (buildings!)
                   check=True, capture_output=True)
    return out


def build_all() -> None:
    for name in NETS:
        build_net(name)


def buildings(cfg: Config) -> list[Polygon]:
    """Building footprints that block line of sight. Blind intersection: one block per corner."""
    if cfg.scenario.name != "blind_intersection":
        return []
    s, size = cfg.scenario.setback, 200.0
    return [box(-s - size, -s - size, -s, -s), box(s, -s - size, s + size, -s),
            box(-s - size, s, -s, s + size), box(s, s, s + size, s + size)]


def _add_types(conn) -> None:
    for name, (length, width, decel, color) in VTYPES.items():
        conn.vehicletype.copy("DEFAULT_VEHTYPE", name)
        conn.vehicletype.setLength(name, length)
        conn.vehicletype.setWidth(name, width)
        conn.vehicletype.setMinGap(name, 0.5)
        conn.vehicletype.setMaxSpeed(name, 45.0)
        conn.vehicletype.setAccel(name, 10.0)
        conn.vehicletype.setDecel(name, 10.0)
        conn.vehicletype.setEmergencyDecel(name, 10.0)
        conn.vehicletype.setColor(name, color)


def _spec(vid, vtype, v0, equipped, **kw) -> VehicleSpec:
    length, width, decel, color = VTYPES[vtype]
    kw.setdefault("color", color)
    return VehicleSpec(vid, vtype, length, width, v0, decel, equipped, **kw)


def spawn(conn, cfg: Config, rng: np.random.Generator) -> list[tuple[VehicleSpec, str, float]]:
    """Add routes/vehicles to the running simulation. Returns (spec, route, departPos) per vehicle."""
    _add_types(conn)
    sc = cfg.scenario
    out = []
    if sc.name == "blind_intersection":
        conn.route.add("r_main", ["w2c", "c2e"])
        conn.route.add("r_cross", ["s2c", "c2n"])
        v_e = sc.ego_speed + rng.uniform(-sc.speed_jitter, sc.speed_jitter)
        v_v = sc.violator_speed + rng.uniform(-sc.speed_jitter, sc.speed_jitter)
        offset = rng.uniform(-sc.arrival_jitter, sc.arrival_jitter)
        le, lv = conn.lane.getLength("w2c_0"), conn.lane.getLength("s2c_0")
        out.append((_spec("ego", "car", v_e, True), "r_main", le - v_e * sc.arrival_time))
        out.append((_spec("violator", "car", v_v, False, color=(255, 120, 0, 255)),
                    "r_cross", lv - v_v * (sc.arrival_time + offset)))
    elif sc.name == "sudden_braking":
        conn.route.add("r_hwy", ["ab"])
        front = 800.0
        prev_len = None
        for i, vtype in enumerate(sc.platoon):
            if prev_len is not None:
                gap = sc.cruise_speed * (sc.headway + rng.uniform(-sc.headway_jitter, sc.headway_jitter))
                front -= prev_len + gap
            lead = i == 0
            spec = _spec("lead" if lead else f"v{i}_{vtype}", vtype, sc.cruise_speed, not lead,
                         brake_at=sc.brake_time if lead else None, brake_decel=sc.brake_decel)
            if lead:
                spec.color = (255, 120, 0, 255)
            out.append((spec, "r_hwy", front))
            prev_len = VTYPES[vtype][0]
    else:
        raise ValueError(f"unknown scenario {sc.name}")

    for spec, route, pos in out:
        conn.vehicle.add(spec.id, route, typeID=spec.vtype, depart="0",
                         departPos=f"{max(pos, 0.0):.2f}", departSpeed="0")
        conn.vehicle.setColor(spec.id, spec.color)
    return out
