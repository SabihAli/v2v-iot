"""Oracle-referenced metrics: encounters, collisions, lead/response time, false warnings, network stats."""
from __future__ import annotations

import math
from collections import defaultdict

import numpy as np

from .config import Config
from .predict import BRAKE, WARN, Predictor


def _mean(xs) -> float:
    return float(np.mean(xs)) if len(xs) else math.nan


class Recorder:
    def __init__(self, cfg: Config, specs, predictor: Predictor):
        self.equipped = {s.id for s in specs if s.equipped}
        self.cfg = cfg.metrics
        self.pred = predictor
        self.oracle_series: dict = defaultdict(list)   # (a, o) -> [(t, oracle level)]
        self.oracle_onset: dict = {}                    # (a, o) -> first t oracle >= WARN
        self.agent_prev: dict = defaultdict(int)        # (a, o) -> agent's last raw level
        self.warn_onsets: list = []                     # (a, o, t)
        self.brake_onsets: list = []                    # (a, o, t)
        self.first_warn: dict = {}                      # (a, o) -> t
        self.first_warn_aoi: dict = {}                  # (a, o) -> (aoi, source)
        self.brake_applied: dict = {}                   # a -> first t safety braking reached the wheels
        self.pred_dmin: dict = {}                       # pair -> min oracle-predicted gap
        self.gap: dict = {}                             # pair -> (min actual gap, t)
        self.collisions: dict = {}                      # pair -> t
        self.aoi_v2v: list = []
        self.lead: list = []

    def log(self, t: float, snap: dict, decisions: dict) -> None:
        for a in self.equipped:
            if a not in snap:
                continue
            dec = decisions.get(a)
            agent_risk = {r.other: r for r in dec.risks} if dec else {}
            for o, so in snap.items():
                if o == a:
                    continue
                key, pair = (a, o), frozenset((a, o))
                # oracle: same predictor, perfect instantaneous information
                r = self.pred.assess(snap[a], so)
                self.oracle_series[key].append((t, r.level))
                if r.level >= WARN and key not in self.oracle_onset:
                    self.oracle_onset[key] = t
                self.pred_dmin[pair] = min(self.pred_dmin.get(pair, math.inf), r.d_min)
                if r.gap0 < self.gap.get(pair, (math.inf, 0))[0]:
                    self.gap[pair] = (r.gap0, t)
                # agent's own view of this target
                ar = agent_risk.get(o)
                lvl = ar.level if ar else 0
                prev = self.agent_prev[key]
                if lvl >= WARN and prev < WARN:
                    self.warn_onsets.append((a, o, t))
                    if key not in self.first_warn:
                        self.first_warn[key] = t
                        self.first_warn_aoi[key] = (ar.aoi, ar.source)
                        # warning lead time = true time-to-collision when the hazard is first flagged
                        if math.isfinite(r.ttc):
                            self.lead.append(r.ttc)
                if lvl >= BRAKE and prev < BRAKE:
                    self.brake_onsets.append((a, o, t))
                self.agent_prev[key] = lvl
            if dec and dec.safety_accel < 0 and a not in self.brake_applied:
                self.brake_applied[a] = t
            if dec:
                self.aoi_v2v.extend(r.aoi for r in dec.risks if r.source == "v2v")

    def collision(self, t: float, i: str, j: str) -> None:
        self.collisions.setdefault(frozenset((i, j)), t)

    def _is_false(self, a: str, o: str, t: float) -> bool:
        w = self.cfg.false_window
        return not any(lvl >= WARN for tt, lvl in self.oracle_series[(a, o)] if t - w <= tt <= t + w)

    def summary(self, channel=None) -> dict:
        encounters = {p for p, d in self.pred_dmin.items() if d < self.cfg.encounter_margin}
        encounters |= set(self.collisions)
        lead = self.lead
        resp = []
        for a, tb in self.brake_applied.items():
            onsets = [t for (x, _), t in self.oracle_onset.items() if x == a]
            if onsets:
                resp.append(tb - min(onsets))
        false_w = [w for w in self.warn_onsets if self._is_false(*w)]
        false_b = [b for b in self.brake_onsets if self._is_false(*b)]
        aoi_first = [aoi for aoi, src in self.first_warn_aoi.values()]
        gaps = [g for g, _ in self.gap.values()]
        n_coll = len(self.collisions)
        return {
            "collided": int(n_coll > 0),
            "n_collisions": n_coll,
            "n_encounters": len(encounters),
            "collision_rate": n_coll / len(encounters) if encounters else 0.0,
            "min_gap": max(0.0, min(gaps)) if gaps else math.nan,
            "lead_time": _mean(lead),
            "response_time": _mean(resp),
            "n_warnings": len(self.warn_onsets),
            "n_false_warnings": len(false_w),
            "false_warning_rate": len(false_w) / len(self.warn_onsets) if self.warn_onsets else 0.0,
            "n_brakes": len(self.brake_onsets),
            "n_unnecessary_brakes": len(false_b),
            "aoi_first_warning": _mean(aoi_first),
            "mean_aoi_v2v": _mean(self.aoi_v2v),
            "pdr": channel.pdr if channel else math.nan,
            "packets_sent": channel.sent if channel else 0,
        }
