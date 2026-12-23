"""sumo-gui presentation layer for the demo: dark theme, scenery, vehicle labels,
sensor/V2V overlays and an on-screen status bar. Only used when cfg.sim.gui is True."""
from __future__ import annotations

import math
import time
from pathlib import Path

from .predict import BRAKE, EMERGENCY, NONE, WARN

SETTINGS = Path(__file__).with_name("gui_settings.xml")
VIEW = "View #0"

COL = {
    "ego": (66, 165, 245, 255), "hazard": (186, 104, 200, 255), "car": (176, 190, 197, 255),
    "truck": (120, 144, 156, 255), "crashed": (255, 255, 255, 255),
    "warn": (255, 235, 59, 255), "brake": (255, 145, 0, 255), "emergency": (229, 57, 53, 255),
    "ground": (88, 93, 103, 255), "building": (38, 42, 50, 255), "roof": (48, 53, 63, 255),
    "grass": (33, 48, 38, 255), "tree": (46, 82, 58, 255), "marking": (230, 230, 230, 255),
    "fov": (0, 188, 212, 26), "seen": (102, 187, 106, 255), "v2v": (0, 188, 212, 255),
    "hidden": (239, 83, 80, 255), "none": (0, 0, 0, 0),
}
LEVEL_COL = {WARN: COL["warn"], BRAKE: COL["brake"], EMERGENCY: COL["emergency"]}
LEVEL_TXT = {NONE: "cruising", WARN: "WARNING", BRAKE: "BRAKING", EMERGENCY: "EMERGENCY BRAKE"}
TITLE = {"none": "NO ASSISTANCE", "local": "LOCAL SENSING ONLY",
         "v2v": "LOCAL SENSING  +  V2V", "oracle": "PERFECT INFORMATION"}
RING_LIFE = 0.5      # s a V2V broadcast "pulse" stays visible
RING_RADIUS = 45.0   # m


def circle(cx, cy, r, n=32):
    return [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n)) for i in range(n)]


def bar(p, q, w):
    """Thin filled rectangle from p to q (SUMO draws filled shapes more reliably than open lines)."""
    dx, dy = q[0] - p[0], q[1] - p[1]
    n = math.hypot(dx, dy) or 1.0
    ox, oy = -dy / n * w / 2, dx / n * w / 2
    return [(p[0] + ox, p[1] + oy), (q[0] + ox, q[1] + oy), (q[0] - ox, q[1] - oy), (p[0] - ox, p[1] - oy)]


class GuiOverlay:
    def __init__(self, conn, cfg, specs: dict, buildings):
        self.c, self.cfg, self.specs = conn, cfg, specs
        self.mode = cfg.mode
        ids = list(specs)
        if cfg.scenario.name == "blind_intersection":
            self.junction = True
            self.focus, self.hazard = "ego", "violator"
            self.names = {"ego": "EGO", "violator": "VIOLATOR"}
        else:
            self.junction = False
            self.hazard = ids[0]
            truck = next((i for i, v in enumerate(ids) if specs[v].vtype == "truck"), len(ids) - 2)
            self.focus = ids[min(truck + 1, len(ids) - 1)]          # the car hidden behind the truck
            self.names = {v: ("LEAD" if i == 0 else ("TRUCK" if specs[v].vtype == "truck" else f"CAR {i + 1}")) for i, v in enumerate(ids)}
        self.tx_time = -math.inf
        self.collision_t = None
        self.speed = max(0.05, cfg.sim.gui_speed)   # 1.0 = real time, 0.5 = half speed
        self._wall0 = self._t0 = None
        self._crashed: set = set()
        self._scenery(buildings)
        self._overlays()
        for vid, s in specs.items():
            conn.vehicle.setShapeClass(vid, "truck" if s.vtype == "truck" else "passenger")
        self._camera()

    # ---------------------------------------------------------------- static
    def _poly(self, pid, shape, color, layer, fill=True, width=1.0):
        self.c.polygon.add(pid, shape, color, fill=fill, layer=layer, lineWidth=width)

    def _scenery(self, buildings):
        if self.junction:
            self._poly("ground", [(-400, -400), (400, -400), (400, 400), (-400, 400)], COL["ground"], -3)
            for i, b in enumerate(buildings):
                self._poly(f"bld{i}", list(b.exterior.coords), COL["building"], -2)
                roof = b.buffer(-3.0)
                if not roof.is_empty:
                    self._poly(f"roof{i}", list(roof.exterior.coords), COL["roof"], -1.5)
            # stop line where the minor road meets the junction (the violator ignores it)
            x, y = self.c.lane.getShape("s2c_0")[-1]
            self._poly("stopline", bar((x - 1.6, y - 0.4), (x + 1.6, y - 0.4), 0.5), COL["marking"], 1)
        else:
            shape = self.c.lane.getShape("ab_0")
            y0 = shape[0][1]
            self._poly("verge_n", [(-50, y0 + 3.2), (3100, y0 + 3.2), (3100, y0 + 80), (-50, y0 + 80)], COL["grass"], -2)
            self._poly("verge_s", [(-50, y0 - 3.2), (3100, y0 - 3.2), (3100, y0 - 80), (-50, y0 - 80)], COL["grass"], -2)
            self._poly("shoulder", [(-50, y0 - 3.2), (3100, y0 - 3.2), (3100, y0 + 3.2), (-50, y0 + 3.2)],
                       COL["ground"], -2.5)
            for k, x in enumerate(range(0, 3000, 28)):
                for side, off in (("n", 14 + 9 * (k % 3)), ("s", -16 - 8 * ((k + 1) % 3))):
                    self._poly(f"tree{side}{k}", circle(x + 7 * (k % 2), y0 + off, 3.5 + (k % 2), 14), COL["tree"], -1)

    def _overlays(self):
        hidden = [(0, 0), (0.01, 0), (0, 0.01)]
        self._poly("fov", hidden, COL["none"], 1)
        self._poly("sight", hidden, COL["none"], 2)
        self._poly("ring", circle(0, 0, 1), COL["none"], 2, fill=False, width=0.5)
        for pid in ("hud_title", "hud_status"):
            self.c.poi.add(pid, 0, 0, COL["none"], layer=10, width=0.1, height=0.1)

    def _camera(self):
        self.c.gui.setSchema(VIEW, "v2v-demo")
        # zoom 100 = whole network fits the window; both networks are ~600 m across in y-extent terms
        if self.junction:
            self.c.gui.setOffset(VIEW, 0, 0)
            self.c.gui.setZoom(VIEW, 360)
        else:
            middle = list(self.specs)[len(self.specs) // 2]      # the truck: keeps the whole platoon in view
            self.c.gui.trackVehicle(VIEW, middle)
            self.c.gui.setZoom(VIEW, 2200)

    # --------------------------------------------------------------- dynamic
    def update(self, t: float, snap: dict, decisions: dict, crashed: set, tx_ids) -> None:
        c = self.c
        if not getattr(self, "_camera_set", False):     # window has its final size now
            self._camera()
            self._camera_set = True
        self._pace(t)
        for vid, s in snap.items():
            spec = self.specs[vid]
            lvl = decisions[vid].level if vid in decisions else NONE
            if vid in crashed:
                color = COL["crashed"]
            elif spec.equipped and lvl > NONE:
                color = LEVEL_COL[lvl]
            elif vid in (self.hazard,) or vid == "violator":
                color = COL["hazard"]
            elif vid == "ego":
                color = COL["ego"]
            else:
                color = COL["truck"] if spec.vtype == "truck" else COL["car"]
            c.vehicle.setColor(vid, color)
            name = self.names.get(vid, vid)
            if not self.junction:            # platoon: cars bunch up, so keep labels short (colour = state)
                label = f"{name} CRASHED" if vid in crashed else name
            elif vid in crashed:             # one label per crash site is enough
                label = "" if vid == self.hazard and self.focus in crashed else f"{name}  CRASHED"
            else:
                label = f"{name}  {s.v * 3.6:.0f} km/h"
                if spec.equipped and lvl > NONE:
                    label += f"  {LEVEL_TXT[lvl]}"
            c.vehicle.setParameter(vid, "label", label)

        self._crashed = crashed
        self._snap_ids = set(snap)
        if crashed and self.collision_t is None:
            self.collision_t = t

        f, h = snap.get(self.focus), snap.get(self.hazard)
        risk, state = None, "out of range"
        if f is not None and self.junction:   # in the platoon the sight line tells the story
            self._draw_fov(f)
        if f is not None and h is not None:
            dec = decisions.get(self.focus)
            risk = next((r for r in dec.risks if r.other == self.hazard), None) if dec else None
            if self.mode == "oracle":
                state, col = "known (perfect information)", COL["seen"]
            elif risk is None:
                state, col = "HIDDEN", COL["hidden"]
            elif risk.source == "sensor":
                state, col = "SEEN by sensor", COL["seen"]
            else:
                state, col = f"KNOWN via V2V (info age {risk.aoi:.2f} s)", COL["v2v"]
            if self.mode == "none":
                state, col = "no safety system", COL["hidden"]
            c.polygon.setShape("sight", bar(f.front(), (h.x, h.y), 0.35))
            c.polygon.setColor("sight", col)
        else:
            c.polygon.setColor("sight", COL["none"])

        # V2V broadcast pulse from the hazard vehicle
        if self.mode == "v2v" and h is not None:
            if self.hazard in tx_ids:
                self.tx_time = t
            age = t - self.tx_time
            if age < RING_LIFE:
                c.polygon.setShape("ring", circle(h.x, h.y, 3 + RING_RADIUS * age / RING_LIFE))
                c.polygon.setColor("ring", (0, 188, 212, int(220 * (1 - age / RING_LIFE))))
            else:
                c.polygon.setColor("ring", COL["none"])

        self._hud(t, f, decisions, risk, state)

    def _draw_fov(self, f):
        sc = self.cfg.sensor
        fx, fy = f.front()
        half = math.radians(sc.fov_deg) / 2
        arc = [(fx + sc.range * math.cos(f.heading + a), fy + sc.range * math.sin(f.heading + a))
               for a in [-half + 2 * half * i / 16 for i in range(17)]]
        self.c.polygon.setShape("fov", [(fx, fy)] + arc)
        self.c.polygon.setColor("fov", COL["fov"] if self.mode != "none" else COL["none"])

    def _hud(self, t, f, decisions, risk, state):
        c = self.c
        title = TITLE[self.mode]
        if self.collision_t is not None:
            title += f"   |   COLLISION at t = {self.collision_t:.1f} s"
        fname, hname = self.names.get(self.focus, self.focus), self.names.get(self.hazard, self.hazard)
        lvl = decisions[self.focus].level if f is not None and self.focus in decisions else NONE
        status = f"t = {t:4.1f} s     {fname}: {LEVEL_TXT[lvl]}     {hname}: {state}"
        if risk is not None and math.isfinite(risk.ttc) and risk.level > NONE:
            status += f"     time to collision {risk.ttc:.1f} s"
        if self.collision_t is not None and self.focus in self._crashed:
            status = f"t = {t:4.1f} s     {fname} was hit: the hazard was detected too late"
        elif self.collision_t is not None:
            status = f"t = {t:4.1f} s     collision in the platoon     {fname}: {LEVEL_TXT[lvl]}"
        if self.junction:
            tx, ty, sx, sy = 0, 62, 0, -62
        else:
            mid = list(self.specs)[len(self.specs) // 2]
            x, y = c.vehicle.getPosition(mid) if mid in self._snap_ids else c.poi.getPosition("hud_title")
            tx, ty, sx, sy = x, y + 22, x, y - 22
        c.poi.setPosition("hud_title", tx, ty)
        c.poi.setPosition("hud_status", sx, sy)
        c.poi.setParameter("hud_title", "label", title)
        c.poi.setParameter("hud_status", "label", status)

    def _pace(self, t: float) -> None:
        """Hold simulated time to wall-clock time (TraCI-driven steps ignore sumo-gui's delay)."""
        now = time.perf_counter()
        if self._wall0 is None:
            self._wall0, self._t0 = now, t
            return
        ahead = self._wall0 + (t - self._t0) / self.speed - now
        if ahead > 0:
            time.sleep(ahead)

    def pause(self, seconds: float) -> None:
        time.sleep(seconds)
        if self._wall0 is not None:
            self._wall0 += seconds
