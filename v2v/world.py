"""Per-vehicle world model: fuses sensor detections and V2V packets, tracks age of information."""
from __future__ import annotations

from .core import VehicleState, extrapolate


class TrackTable:
    def __init__(self, max_age: float):
        self.max_age = max_age
        self._obs: dict[str, dict[str, VehicleState]] = {}   # id -> source -> newest observation

    def ingest(self, states, source: str) -> None:
        for s in states:
            per_src = self._obs.setdefault(s.id, {})
            old = per_src.get(source)
            if old is None or s.t >= old.t:
                per_src[source] = s

    def tracks_at(self, t: float) -> list[tuple[VehicleState, float, str]]:
        """Return (state extrapolated to t, age of information, source) for each live track."""
        out = []
        for vid in list(self._obs):
            # newest observation wins; on a tie prefer the sensor
            src, best = max(self._obs[vid].items(), key=lambda kv: (kv[1].t, kv[0] == "sensor"))
            age = t - best.t
            if age > self.max_age:
                del self._obs[vid]
                continue
            out.append((extrapolate(best, t), age, src))
        return out
