# V2V Collision Avoidance — SUMO + Python

CS-335 Internet of Things · BESE-14A. Design: [ARCHITECTURE.md](ARCHITECTURE.md) · Plan: [BUILD_PLAN.md](BUILD_PLAN.md) · Results: [results/summary.md](results/summary.md)

Every equipped vehicle runs **Sense → Exchange → Predict → Act** each 50 ms simulation step. SUMO provides roads, motion and collision detection. Python provides sensing with occlusion, the V2V channel, the world model, prediction and braking.

## Setup

```bash
pip install -r requirements.txt     # eclipse-sumo ships the SUMO binaries; no SUMO_HOME needed
python -m pytest -q tests           # 12 tests, including a SUMO end-to-end check
```

## Run

```bash
python demo.py                                  # sumo-gui: blind junction, local then V2V, same seed
python demo.py --mode v2v --speed 0.3           # one mode, slow motion (1.0 = real time)
python demo.py --scenario sudden_braking --compare
python -m experiments.run                       # all sweeps → results/<exp>/runs.csv  (~4,700 trials)
python -m experiments.run visibility --seeds 5  # one quick sweep
python -m experiments.analyze                   # figures + results/summary.md
```

What the GUI shows (dark theme in [v2v/gui_settings.xml](v2v/gui_settings.xml), overlays in [v2v/gui.py](v2v/gui.py)):
- **Vehicle colours:** blue = ego, purple = the hazard (violator or platoon lead), grey = other traffic, yellow = warning, orange = braking, red = emergency braking, white = crashed.
- **Sight line** from the watched car to the hazard: red = hidden, green = seen by the sensor, cyan = known only through V2V.
- **Shaded cone:** the ego's sensor field of view (intersection only).
- **Expanding cyan ring:** a V2V broadcast from the hazard vehicle.
- **Top line:** the mode, plus the collision time if a crash happens.
- **Bottom line:** time, the watched car's state, how the hazard is known (with info age), and time to collision.

## Modes (same seed = same traffic)

| Mode | What the vehicle knows |
|---|---|
| `none` | Nothing: normal driving only, no safety system (shows the scenario is dangerous) |
| `local` | Onboard sensor only: 80 m, 120° field of view, blocked by buildings and other vehicles |
| `v2v` | Sensor + V2V packets: 300 m range, configurable delay, loss and rate |
| `oracle` | Perfect, instant knowledge (upper bound) |

## Scenarios

- **`blind_intersection`:** the main road crosses a minor road, with buildings at all four corners (`scenario.setback` sets how close they are). A car on the minor road ignores right of way and reaches the junction at the same moment as the ego car.
- **`sudden_braking`:** a five-vehicle platoon (car, car, truck, car, car) at 90 km/h. The lead car brakes at 8 m/s². The cars behind the truck cannot see past it.

## Code map

| Path | What it does |
|---|---|
| [v2v/sim.py](v2v/sim.py) | Main loop: snapshot → deliver packets → agents decide → actuate → broadcast → record → step |
| [v2v/agent.py](v2v/agent.py) | One vehicle: perceive (by mode), predict, decide; IDM driver + safety system |
| [v2v/sensing.py](v2v/sensing.py) | Range, field of view, line of sight through buildings and vehicles (Shapely) |
| [v2v/comms.py](v2v/comms.py) | Safety-message packet; broadcast channel with range, delay, jitter, loss and NLOS |
| [v2v/world.py](v2v/world.py) | Track table: merges sensor and V2V data, dead reckoning, age of information |
| [v2v/predict.py](v2v/predict.py) | Constant-acceleration prediction; time-to-collision, minimum gap, required deceleration; risk level |
| [v2v/policy.py](v2v/policy.py) | Hysteresis, actuation delay, pre-brake / brake / emergency; IDM car-following |
| [v2v/metrics.py](v2v/metrics.py) | Oracle-based encounters, lead time, response time, false warnings, delivery ratio, age of information |
| [v2v/scenarios.py](v2v/scenarios.py) | Builds networks (netconvert), buildings and vehicle spawns |
| [v2v/config.py](v2v/config.py) | Every parameter, with defaults |

## Key modelling decisions

- **SUMO's own crash avoidance is switched off** for every vehicle (`speedMode 32`). Python is the only thing controlling speed, so collisions are possible and are detected by SUMO, including inside junctions.
- **Metrics are judged against an oracle:** the same predictor running on perfect, instant data defines encounters, when a hazard starts and false warnings. Lead time is the true time-to-collision at the moment of the first warning.
- **Simplifications:**
  - Prediction assumes constant acceleration along a straight line.
  - Sensor and V2V tracks are matched by vehicle id, so no data association is needed.
  - The channel is a statistical model (Bernoulli loss plus delay), not a full radio-network simulator.
