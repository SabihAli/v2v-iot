# V2V Collision Avoidance System — Architecture

CS-335 Internet of Things · BESE-14A
Source: [proposal.md](proposal.md)

---

## 1. Goal

Make a controlled, repeatable experiment that shows **when V2V communication prevents collisions that onboard sensors alone cannot** (because a vehicle is blocked from view by a building or another vehicle) and **how delay, packet loss and broadcast rate reduce that benefit**.

The system has three layers:

1. **Physical world.** SUMO simulates roads, vehicles, motion and collisions.
2. **Per-vehicle intelligence.** Python runs a Sense → Exchange → Predict → Act loop on every equipped vehicle.
3. **Experiment harness.** It runs matched trials across scenarios and parameters, records metrics and produces plots.

---

## 2. System overview

```mermaid
flowchart LR
    subgraph SUMO["SUMO (sumo / sumo-gui)"]
        NET[Road network<br/>.net.xml]
        POLY[Buildings / obstacles<br/>.poly.xml]
        ROU[Traffic & routes<br/>.rou.xml]
        COLL[Collision detection]
    end

    subgraph PY["Python controller (one process per run)"]
        LOOP[Simulation loop<br/>TraCI / libsumo]
        GT[Ground-truth snapshot]
        subgraph AGENTS["Vehicle agents (one per equipped car)"]
            S[Sense] --> W[World model]
            RX[V2V inbox] --> W
            W --> P[Predict]
            P --> A[Decide & Act]
            A --> TX[Broadcast]
        end
        CH[V2V channel model<br/>range · delay · loss · rate]
        ORA[Oracle & metrics recorder]
    end

    subgraph EXP["Experiment harness"]
        CFG[YAML configs]
        RUN[Sweep runner<br/>multiprocessing]
        DATA[(Parquet / CSV logs)]
        AN[Analysis & plots]
    end

    SUMO <-->|state / commands| LOOP
    LOOP --> GT --> S
    TX --> CH --> RX
    GT --> ORA
    A -->|setSpeed / slowDown| LOOP
    CFG --> RUN --> PY
    ORA --> DATA --> AN
```

Key principle: **an agent never reads SUMO directly for other vehicles.** It sees only (a) its own state, (b) what its sensor model lets through, and (c) V2V packets that the channel delivered. Only the oracle and metrics recorder see the full ground truth.

---

## 3. Simulation loop (timing and ordering)

| Parameter | Default | Notes |
|---|---|---|
| SUMO step `Δt` | 0.05 s | Small enough for realistic delays such as 20–100 ms |
| Sensor update | every step | Configurable |
| V2V broadcast rate | 10 Hz | Swept from 1 to 20 Hz |
| Prediction horizon | 5 s at 0.1 s resolution | |

Order of operations in each step (every agent works from the **same snapshot**, so no vehicle gets an advantage from update order):

```
for each step t:
  1. snapshot   = read all vehicle states (one batch of TraCI subscriptions)
  2. channel.deliver(t)        -> pushes due packets into each receiver's inbox
  3. for each agent:            sense(snapshot) ; ingest(inbox) ; predict ; decide
  4. for each agent:            apply command (setSpeed / slowDown)
  5. for each agent due to TX:  channel.send(packet stamped t)
  6. oracle.update(snapshot) ; recorder.log(...)
  7. simulationStep()
  8. collisions = getCollisions() -> recorder
```

Delays that are not a multiple of `Δt` deliver at the next step boundary. Each packet carries its generation timestamp, and the receiver extrapolates it to the current time, so rounding only adds a little staleness.

---

## 4. Making collisions possible in SUMO (the most important design decision)

**SUMO avoids collisions by default.** Its car-following model and junction logic will never crash a car. If we leave them on, the baseline never collides and the experiment shows nothing. We therefore split vehicles into two classes:

| Class | Who controls speed | SUMO safety | Purpose |
|---|---|---|---|
| **Agent vehicles** | Our Python driver model, which calls `setSpeed` every step | Off: `setSpeedMode(id, 0)` | Vehicles under test. Collisions are possible. |
| **Background vehicles** | SUMO (Krauss) | On | Realistic surrounding traffic and occluders |
| **Violators** (scenario-specific) | SUMO, but ignoring right of way | Partly off (right-of-way bits cleared, `jmIgnoreFoeProb=1`) | The hidden hazard, e.g. a car that runs the junction |

SUMO launch options:

```
--collision.action warn --collision.check-junctions true
--collision.mingap-factor 0 --step-length 0.05 --seed <seed>
```

SUMO still handles routing and lane-following for agents. We take over **only longitudinal control** (speed and braking), which is all the proposal needs.

**Driver model for agents** (`agents/driver.py`): an IDM-style cruise and car-following controller that sees **only what the agent's world model contains**, plus a configurable **human reaction delay** (about 1.0–1.5 s) when it responds to a warning. In autonomous emergency braking (AEB) mode there is only an actuation delay (about 0.2 s). Acceleration and deceleration limits are enforced in Python, because speed mode 0 turns off SUMO's limits.

---

## 5. Components

### 5.1 Scenario layer (`scenarios/`)

Each scenario is a folder of SUMO files, generated by script from small plain-XML node and edge definitions (`netconvert`). The networks are therefore reproducible and their parameters can be changed.

| Scenario | Layout | Hidden hazard | Swept parameters |
|---|---|---|---|
| **Blind intersection** | Four-way junction with buildings (polygons) at the corners | A violator on the cross street that is not visible until about 10–20 m from the junction | Approach speeds, building setback (visibility), arrival-time offset |
| **Sudden braking** | Two-lane highway with a platoon of 3–6 cars, where car 2 is a truck that blocks the view | Lead car brakes at about 8 m/s²; the cars behind cannot see it | Speed, headway, truck size, braking strength |
| **Urban grid** | 4×4 to 6×6 grid with building blocks, random traffic, a share of violators | Many emergent blind-junction conflicts | Density (vehicles/h), violator probability, speed limit |

Matched starting conditions come from **fixed seeds per trial**. The same seed produces the same departures, routes and violator choices in every mode (Section 6).

### 5.2 Sensing (`sensing/`)

- **Range:** forward-facing sector sensor (default 60 m radius, ±60° field of view) plus a short-range all-around sensor (default 10 m).
- **Line of sight:** a target counts as visible if the segment from the ego to at least one corner of the target's footprint **does not cross** any building polygon or another vehicle's footprint. Implemented with Shapely and an STRtree spatial index over static polygons, rebuilt each step for vehicle footprints.
- **Noise (optional):** Gaussian noise on position and speed, with configurable σ.
- **Output:** a list of `Detection(id, t, x, y, v, heading, a, length, width, source="sensor")`.

### 5.3 V2V channel (`comms/`)

Modelled as a **broadcast medium**, not a full network stack. A full network simulator such as Veins/OMNeT++ is unnecessary for the questions we are asking.

**Packet** (`comms/packet.py`), modelled on the SAE J2735 Basic Safety Message (BSM) and ETSI Cooperative Awareness Message (CAM). About 60 bytes:

| Field | Type | Purpose |
|---|---|---|
| `sender_id`, `seq` | str, int | Duplicate detection and loss statistics |
| `t_gen` | float | Generation time, used for extrapolation and staleness |
| `x, y, heading` | float | Position and pose |
| `speed, accel` | float | Motion state |
| `brake_flag`, `hard_brake` | bool | Emergency electronic brake light |
| `length, width` | float | Footprint |
| `next_lanes` (optional) | list | Intent: intended path through the next junction |

**Channel** (`comms/channel.py`):

```
send(pkt):  for each receiver r within range R of sender at t_gen:
               if rng.random() < loss_prob(d, los): drop
               else: schedule delivery at t_gen + delay (+ jitter)
deliver(t): pop all due events from a heap -> r.inbox
```

| Knob | Default | Sweep |
|---|---|---|
| Range `R` | 300 m | 50–500 m |
| Base delay | 20 ms | 0–1000 ms |
| Jitter | 0–10 ms uniform | |
| Loss model | Bernoulli `p` | 0–90 %; optional Gilbert–Elliott model for bursty loss |
| Distance-dependent loss (optional) | `p(d) = p0 + (1-p0)·(d/R)^k` | |
| Non-line-of-sight penalty (optional) | Extra loss probability when buildings block the path | |
| Broadcast rate | 10 Hz | 1–20 Hz |

The channel uses its **own random number stream**. Changing the loss settings therefore does not change the traffic.

### 5.4 World model / track table (`world/`)

One table per agent, keyed by vehicle id. It merges sensor detections and V2V packets:

- **Update rule:** keep the newest observation per source. When predicting, use the sensor observation if it is from this step; otherwise use the V2V observation **extrapolated** from `t_gen` to now with constant acceleration (`v ≥ 0`).
- **Age of information (AoI):** `now − t_obs` is stored for each track and logged. This is how we measure *when the information becomes too stale to help*.
- **Expiry:** a track is dropped after `max_age` (default 1 s).
- Duplicates (one vehicle seen by both sensor and V2V) are resolved by id, since SUMO ids are shared. A real system would need data association; we state this simplification in the report.

### 5.5 Prediction and conflict detection (`predict/`)

For each pair of ego and track:

1. **Trajectory prediction** over horizon `H`:
   - v1: **constant acceleration along heading** (CTRA without turn rate), with speed clamped at 0.
   - v2 (stretch): **path-aware**. The ego follows its known route geometry from SUMO lane shapes. Other vehicles follow their `next_lanes` intent if their packet includes it, and fall back to v1 otherwise.
2. **Separation profile:** `d(τ)` is the distance between footprints, approximated as oriented rectangles or two circles per car, at each `τ ∈ [0, H]`.
3. **Outputs:**
   - `d_min` and `τ_min`: smallest predicted separation and when it happens.
   - `TTC`: first `τ` where `d(τ) < margin`, or ∞ if that never happens.
   - For car-following pairs, the closed-form `TTC = gap / closing_speed`.
   - `a_req`: deceleration needed to stop before the conflict point, `v² / (2·(s − margin))`.

The cost is O(N·k), where k is the number of tracks per agent. A KD-tree pre-filter (`scipy.spatial.cKDTree`) skips pairs that are more than `2·v_max·H` apart.

### 5.6 Decision and actuation (`decide/`)

Risk levels with hysteresis:

| Level | Trigger (any) | Response |
|---|---|---|
| NONE | — | Driver model cruises |
| WARN | `TTC < 4.0 s` or `a_req > 2 m/s²` | Warning event logged; car turns yellow in the GUI. In *warning-only* mode, the driver brakes after the reaction time |
| BRAKE | `TTC < 2.5 s` or `a_req > 4 m/s²` | Controlled braking toward the conflict point (`slowDown`) |
| EMERGENCY | `TTC < 1.5 s` or `a_req > 6 m/s²` | Maximum braking (8 m/s²) after actuation delay; car turns red |

Risk is cleared only after it has stayed below the WARN level for 1 s. This stops the vehicle switching rapidly between braking and releasing.

Response modes (config): `warning_only` (human reaction delay) · `aeb` (automatic) · `both`.

### 5.7 Oracle, encounters and metrics (`metrics/`)

The oracle runs the **same predictor on perfect, instant ground truth**. It is the reference used to define the following terms:

- **Encounter:** a pair of vehicles whose oracle-predicted `d_min < encounter_margin` (e.g. 5 m) within `H` at any time. This is the denominator of the collision rate.
- **Hazard onset `t₀`:** the first time the oracle's risk for the pair reaches WARN.
- **False warning:** an agent WARN or worse while the oracle risk for that pair stays NONE for the next 1 s.
- **Unnecessary braking:** a BRAKE or EMERGENCY command that is a false warning.

| Metric | Definition |
|---|---|
| **Collision rate** | collisions ÷ encounters (also collisions ÷ runs for scripted scenarios) |
| **Warning lead time** | `t_collision_or_closest − t_first_agent_warning` |
| **Braking response time** | `t_first_brake_command − t₀` |
| **Min inter-vehicle distance** | Smallest footprint gap per encounter |
| **False warning rate** | False warnings ÷ warnings issued |
| **Network** | Packet delivery ratio, mean and 95th-percentile AoI at the moment of decision |
| **Comfort (optional)** | Peak deceleration and jerk |

### 5.8 Experiment harness (`experiments/`)

- **Config:** YAML files with a scenario, an agent mode, and channel and decision parameters. An experiment file defines a **grid** (the Cartesian product of the swept values) and a number of **seeds**.
- **Modes compared under identical seeds:**
  1. `local` — sensor only (the proposal's baseline)
  2. `v2v` — sensor + V2V (the proposal's system)
  3. `oracle` — perfect instant knowledge (upper bound)
  4. `none` *(optional)* — no assistance (sanity check that the scenarios are actually dangerous)
- **Runner:** `multiprocessing.Pool`. Each worker starts its own headless SUMO (port picked automatically, or `libsumo` for 3–5× speed) and writes one Parquet file per run.
- **Output schema:** `runs.parquet` (one row per run: parameters, seed, collisions, encounters), `events.parquet` (warnings, brakes, collisions with timestamps), `encounters.parquet` (one row per encounter: `d_min`, lead time, response time), and optionally a downsampled `trace.parquet` for demo plots.

### 5.9 Analysis and demo (`analysis/`, `demo/`)

- **Plots:**
  - Collision rate vs. visibility, for each mode
  - Collision rate vs. packet loss, delay and broadcast rate
  - Benefit (local − v2v) vs. AoI, showing the staleness threshold
  - Lead-time distributions
  - False-warning rate vs. thresholds
- **Statistics:** paired comparison per seed. Report the mean difference with a bootstrap 95 % confidence interval (and a McNemar test for collide / no-collide pairs).
- **Demo:** `sumo-gui` with live vehicle colouring (green = normal, yellow = warn, red = brake), V2V range circles drawn as GUI polygons, and a side-by-side replay of the same seed in `local` and `v2v` modes.

---

## 6. Reproducibility and fairness

- One `trial_seed` derives three independent random streams: `traffic` (SUMO `--seed`, departures, violator choices), `channel` (loss and jitter) and `sensor` (noise).
- `local` and `v2v` runs share `traffic` and `sensor` seeds exactly. Once agents react differently, the trajectories diverge, which is the effect we are measuring.
- Every run records its full resolved config, its git commit and the SUMO version in `runs.parquet`.

---

## 7. Repository layout

```
iot/
├─ proposal.md
├─ ARCHITECTURE.md
├─ pyproject.toml            # deps: eclipse-sumo, traci/libsumo, shapely, numpy, scipy,
│                            #       pandas, pyarrow, pyyaml, matplotlib, pytest
├─ configs/
│  ├─ base.yaml
│  ├─ scenarios/{blind_intersection,sudden_braking,urban_grid}.yaml
│  └─ experiments/{visibility_sweep,loss_sweep,delay_sweep,rate_sweep}.yaml
├─ scenarios/
│  ├─ build.py               # plain XML -> netconvert -> .net.xml, + polygons & routes
│  └─ <name>/{*.nod.xml,*.edg.xml,*.poly.xml,*.rou.xml,*.sumocfg}
├─ src/v2v/
│  ├─ sim/        runner.py (main loop), sumo.py (launch, subscriptions), collisions.py
│  ├─ agents/     agent.py (S-E-P-A loop), driver.py (IDM + reaction delay)
│  ├─ sensing/    sensor.py, occlusion.py
│  ├─ comms/      packet.py, channel.py, loss_models.py
│  ├─ world/      track_table.py
│  ├─ predict/    motion.py, conflict.py
│  ├─ decide/     policy.py
│  ├─ metrics/    oracle.py, encounters.py, recorder.py
│  └─ config.py   # typed dataclasses loaded from YAML
├─ experiments/   run.py (sweep CLI), analyze.py (plots & tables)
├─ demo/          gui_demo.py
├─ tests/         unit tests: channel, occlusion, TTC, track extrapolation; scenario smoke tests
└─ results/       (git-ignored) parquet + figures
```

---

## 8. Key interfaces

```python
@dataclass(frozen=True)
class VehicleState:      # ground truth or observation
    id: str; t: float; x: float; y: float; v: float; a: float
    heading: float; length: float; width: float; braking: bool

class Channel:
    def send(self, pkt: Packet, sender: VehicleState, world: Snapshot) -> None: ...
    def deliver(self, t: float) -> dict[str, list[Packet]]: ...   # receiver_id -> packets

class Sensor:
    def observe(self, ego: VehicleState, world: Snapshot) -> list[VehicleState]: ...

class TrackTable:
    def ingest(self, obs: Iterable[VehicleState], source: str) -> None: ...
    def tracks_at(self, t: float) -> list[Track]: ...              # extrapolated, with AoI

class Predictor:
    def assess(self, ego: VehicleState, tracks: list[Track]) -> list[Risk]: ...

class Policy:
    def decide(self, ego: VehicleState, risks: list[Risk], t: float) -> Command: ...

class Agent:            # composes the four above
    def step(self, snapshot: Snapshot, inbox: list[Packet], t: float) -> Command: ...
    def maybe_broadcast(self, t: float) -> Packet | None: ...
```

The **mode** (`local` / `v2v` / `oracle`) only changes how the agent is wired:
- `local`: channel is a no-op.
- `v2v`: real channel.
- `oracle`: the sensor returns the full snapshot and the channel is skipped.

The prediction and decision code is identical in all modes, which keeps the comparison fair.

---

## 9. Main risks and mitigations

| Risk | Impact | Mitigation |
|---|---|---|
| SUMO prevents crashes | No baseline collisions, so no result | Section 4: speed mode 0 for agents, right-of-way violators, junction collision checking. **Prototype this first.** |
| Thresholds tuned so `local` also never crashes | No measurable difference | Include the `none` mode; set the visibility sweep so local sensing is genuinely too late (stopping distance > visible distance) |
| False-warning definition disputed | Weak evaluation | Oracle-based definition (Section 5.7), stated explicitly in the report |
| Simulation speed with many runs | Long sweeps | libsumo, headless runs, KD-tree pruning, parallel workers. A blind-intersection run of about 20 s simulated time should take about 1 s. |
| Windows + SUMO setup friction | Lost time | `pip install eclipse-sumo` ships binaries; no system install or `SUMO_HOME` needed |
| Same SUMO ids used for sensor and V2V data | Fusion is unrealistically easy | Stated as a limitation; optional nearest-neighbour association as a stretch goal |

---

## 10. Build order

1. **Spike (de-risk):** blind-intersection net + violator + agent with speed mode 0 → confirm SUMO reports a collision.
2. Core loop: snapshot, agent skeleton, driver model, recorder.
3. Sensor with occlusion → `local` mode works and its collision rate is non-zero.
4. Channel + packets + track table → `v2v` mode; oracle mode.
5. Predictor + policy with hysteresis; unit tests for TTC and extrapolation.
6. Oracle metrics (encounters, false warnings, lead time).
7. Sudden-braking and urban-grid scenarios.
8. Sweep runner + analysis plots.
9. GUI demo + report figures.

Suggested split for three people:
- **A:** scenarios, SUMO integration and driver model (steps 1–2, 7)
- **B:** sensing, channel and world model (steps 3–4)
- **C:** prediction, policy, metrics and analysis (steps 5–6, 8)

All three meet at the shared `VehicleState` and `Packet` interfaces from Section 8, which should be agreed on day 1.

---

## 11. Optional extensions (not in the proposal)

- **Penetration rate:** only X % of vehicles carry V2V.
- **Cooperative perception:** vehicles also forward what their sensors detect (ETSI CPM-style), not only their own state.
- **Packet collisions under congestion:** channel busy ratio grows with density × rate.
- **Adaptive broadcast rate:** send more often when risk is high.
