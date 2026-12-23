"""Live demo in sumo-gui (dark theme, labels, sensor/V2V overlays and a status bar; see README).

    python demo.py                                   # blind junction: local, then V2V, same seed
    python demo.py --mode v2v --setback 6 --seed 3 --speed 0.3   # slow motion
    python demo.py --scenario sudden_braking --compare
"""
from __future__ import annotations

import argparse

from v2v.config import Config
from v2v.sim import run_trial


def show(cfg: Config) -> None:
    r = run_trial(cfg)
    print(f"[{cfg.mode:6s}] collisions={r['n_collisions']}  min gap={r['min_gap']:.2f} m  "
          f"warning lead time={r['lead_time']:.2f} s  braking response={r['response_time']:.2f} s")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", default="blind_intersection", choices=["blind_intersection", "sudden_braking"])
    ap.add_argument("--mode", default=None, choices=["none", "local", "v2v", "oracle"])
    ap.add_argument("--compare", action="store_true", help="run local then v2v with the same seed")
    ap.add_argument("--setback", type=float, default=6.0)
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--loss", type=float, default=0.0)
    ap.add_argument("--delay", type=float, default=0.02)
    ap.add_argument("--speed", type=float, default=0.6, help="playback speed (1 = real time)")
    args = ap.parse_args()

    modes = [args.mode] if args.mode and not args.compare else ["local", "v2v"]
    for mode in modes:
        cfg = Config()
        cfg.update({"mode": mode, "scenario.name": args.scenario, "scenario.setback": args.setback,
                    "sim.seed": args.seed, "sim.gui": True, "sim.gui_speed": args.speed,
                    "channel.loss": args.loss, "channel.delay": args.delay})
        if args.scenario == "sudden_braking":
            cfg.update({"policy.response_delay": 0.5, "sim.duration": 11.0})
        else:   # start closer to the junction so the cars are on screen sooner
            cfg.update({"scenario.arrival_time": 7.0, "sim.duration": 12.0})
        show(cfg)


if __name__ == "__main__":
    main()
