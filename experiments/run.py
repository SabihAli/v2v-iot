"""Experiment runner: expands configs/experiments.yaml into trials and runs them in parallel.

    python -m experiments.run                       # every experiment
    python -m experiments.run visibility loss       # selected ones
    python -m experiments.run --seeds 5             # quick pass
"""
from __future__ import annotations

import argparse
import os
import time
from multiprocessing import Pool
from pathlib import Path

import pandas as pd
import yaml

from v2v import scenarios
from v2v.config import Config
from v2v.sim import run_trial

ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "results"


def _job(job: tuple[dict, dict, dict]) -> dict:
    base, overrides, meta = job
    cfg = Config().update(base).update(overrides)
    try:
        return {**meta, **run_trial(cfg)}
    except Exception as e:   # keep the sweep going; the failure is recorded in the CSV
        return {**meta, "error": repr(e)}


def expand(exp: dict, modes: list[str], seeds: int) -> list:
    (param, values), = exp["sweep"].items()
    jobs = []
    for value in values:
        for mode in modes:
            for seed in range(seeds):
                meta = {"exp": exp["name"], "param": param, "value": value, "mode": mode, "seed": seed}
                jobs.append((exp.get("base", {}), {param: value, "mode": mode, "sim.seed": seed}, meta))
    return jobs


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("names", nargs="*", help="experiments to run (default: all)")
    ap.add_argument("--config", default=str(ROOT / "configs" / "experiments.yaml"))
    ap.add_argument("--seeds", type=int, default=None)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    args = ap.parse_args()

    spec = yaml.safe_load(open(args.config, encoding="utf-8"))
    seeds = args.seeds or spec["seeds"]
    exps = [e for e in spec["experiments"] if not args.names or e["name"] in args.names]
    scenarios.build_all()   # build networks once, before workers start

    with Pool(args.workers) as pool:
        for exp in exps:
            jobs = expand(exp, exp.get("modes", spec["modes"]), seeds)
            t0 = time.time()
            rows = list(pool.imap_unordered(_job, jobs, chunksize=4))
            df = pd.DataFrame(rows).sort_values(["value", "mode", "seed"])
            out = RESULTS / exp["name"]
            out.mkdir(parents=True, exist_ok=True)
            df.to_csv(out / "runs.csv", index=False)
            errs = int(df["error"].notna().sum()) if "error" in df else 0
            print(f"[{exp['name']}] {len(df)} trials in {time.time() - t0:.0f}s"
                  f"{f'  ({errs} errors)' if errs else ''}")
            print(df.pivot_table(index="value", columns="mode", values="collided", aggfunc="mean")
                  .round(2).to_string(), flush=True)


if __name__ == "__main__":
    main()
