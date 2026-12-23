# Build Plan — 1 hour, 4 passes

Scope cut from [ARCHITECTURE.md](ARCHITECTURE.md) to fit one hour:
- Scenarios: **blind intersection** and **sudden braking** (urban grid is dropped; it returns only if time is left).
- Prediction: constant-acceleration model only (path-aware prediction is dropped).
- Logs: CSV instead of Parquet; the sweep runs in parallel with `multiprocessing`.
- Everything else in the architecture is kept: occlusion, channel model, track table with age of information, warn / brake / emergency levels, oracle-based metrics, the four modes, and the sweeps.

| Pass | Phase | Deliverable | Done when |
|---|---|---|---|
| 1 | **Foundation + collision spike** | Dependencies, config dataclasses, scenario builder (two networks + building polygons), SUMO launcher, main simulation loop, collision capture | `none` mode produces a collision in both scenarios |
| 2 | **Vehicle intelligence** | Sensor + occlusion, V2V channel + packets, track table, predictor (TTC / d_min / a_req), policy with hysteresis, driver model, modes `local` / `v2v` / `oracle` | Same seed: `local` collides and `v2v` avoids it |
| 3 | **Metrics + experiments** | Oracle, encounters, lead time, response time, min distance, false warnings, packet delivery ratio / age of information; YAML sweep runner (parallel) → CSV | A sweep over visibility, loss, delay and rate completes |
| 4 | **Analysis + demo + polish** | Plots, summary table, `sumo-gui` demo with coloured vehicles, README, unit tests | Figures in `results/`, demo runs, tests pass |
