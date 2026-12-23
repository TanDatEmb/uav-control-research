# uav-control-research

A MATLAB/Simulink multirotor simulator with a PX4-style autopilot, built for control research.
Parts of the plant come in fidelity levels that you swap between runs (motor and ESC change together); eight are wired in the model today (see the table below).
The autopilot follows PX4 v1.18 (rate, attitude and position loops, control allocation).
It runs as MATLAB code, not as an embedded build.

[Try it](#try-it) · [What works today](#what-works-today) · [How it is built](#how-it-is-built) · [Docs](#documentation) · [Roadmap](docs/ROADMAP.md) · [Contributing](CONTRIBUTING.md)

Needs MATLAB and Simulink **R2025b** (that exact release). Reference vehicle: the PX4 gz x500.

## Try it

```bash
git clone https://github.com/TanDatEmb/uav-control-research && cd uav-control-research
git config core.hooksPath .githooks
```

**In the MATLAB desktop.**
Start MATLAB in the repository folder; it opens the project.
Seven shortcuts in three groups cover flying, plotting and checking:
- *Fly*: "Fly first flight" flies the full flight on the model and plots it, "Fly a case..." lets you pick a case, "Run campaign" flies all ten.
- *Last flight*: "Plot last flight" and "3D replay" show the flight that you flew last in this session.
- *Model*: "Open model" and "Full check".

The same without the desktop, for the full flight. It prints the wall-clock seconds the run took (16 s on 2026-12-23 on the Owner's laptop; the model compile before it took 92 to 110 s, issue #197):

```bash
matlab -batch "addpath('tools'); flight = fly_case('first_flight'); disp(flight.log.sim_time_s)"
```

The shortcuts are listed in [`tools/create_shortcuts.m`](tools/create_shortcuts.m) and covered by `tests/projectShortcutsTest.m`.

**All ten first-flight cases** (all pass on the default set; 832 s on 2026-12-23 on the Owner's laptop with another MATLAB running).
Fly them on the Simulink model and see which cases pass their acceptance limits (this is the "Run campaign" shortcut):

```bash
matlab -batch "addpath('tools'); results = run_campaign(); disp(results(:, {'name','pass','wall_s'}))"
```

The first flight compiles the model, which took 92 to 110 s; a flight on an already compiled model took 4 to 6 s (issue #197, 2026-12-23, reference laptop, other MATLAB jobs running).
The cases are in [`config/scenario/first_flight_cases.m`](config/scenario/first_flight_cases.m), their limits in [`docs/requirements.csv`](docs/requirements.csv).

Run the quality gate before you open a PR (there is no CI, see [AGENTS.md](AGENTS.md)):

```bash
matlab -batch "addpath('tools'); check('Mode','affected')"   # only the tests that your branch affects
matlab -batch "addpath('tools'); check"                      # everything: 1162 tests, 104 min on 2026-12-23 (15bd49e, reference laptop, another MATLAB running)
```

## What works today

"On `main`" means wired into `run_loop` and the model.
A function that exists but is not wired is listed under "Not yet".
The three rotor switches (`ground_effect`, `vortex_ring`, `imbalance` in `p_propulsion` of `config/vehicle/rotor_params.m`) are on `main` but belong to no variant set: you turn one on by editing that config value.

| Area | On `main` | Not yet |
|---|---|---|
| Plant | 6-DOF rigid body, quaternion state, RK4 (4th-order Runge-Kutta) at 0.25 ms, ground contact | CG offset and full inertia ([design](docs/PLANT_ARCHITECTURE.md)) |
| Rotors | five stage blocks over the rotors (ESC, motor electrical, motor mechanical, propeller, hub wrench) and three optional switch blocks (ground effect, vortex ring, imbalance); propeller levels `gzHover`, `gzFull`, `bemt` and tables C_T(J), C_P(J); motor `gzLag` or `dcMotor` (voltage, current, friction) with ESC `passThrough` or `governor` (speed governor with current limits), which change together; rotor body `reactionOnly` or `momentum` (speed change and gyroscopic moment); ground effect, vortex-ring flag and imbalance force are switches, all off by default | ESC duty map (level 2) |
| Environment | air density against altitude (ISA, the standard atmosphere); constant wind and Dryden turbulence from the scenario seed; quadratic body drag | sensors, terrain |
| Power | battery levels `idealSource` (constant 14.8 V), `rint` and `thevenin` (equivalent circuits); `power_bus` comes from the battery block and the state of charge is logged; the battery sags only with the `dcMotor` level, at `gzLag` its current is 0 | `BatteryStatus` topic, temperature |
| Autopilot | PX4-style rate, attitude and position loops, takeoff and land sequence, allocator with desaturation, an ideal estimator that copies the truth | real estimator, commander, failsafes |
| Model | `models/uav_first_flight.slx`, built from one schedule table; propeller, air density, wind, body drag, motor, ESC, battery and rotor body are Variant Subsystems chosen by an enum (the sets `x500_L0`, `x500_L1`, `x500_L2` in `tools/variant_sets.m`; the default flight is L0; `x500_L1` and `x500_L2` also switch on rotor `momentum`); a Dashboard under the top-level blocks with 9 sliders (controller gains, waypoint offsets, a forward force) and 5 lamps (flight states) | settings block and scopes (milestone Simulink v1) |
| Tools | `run_flight` (the model), `run_loop` (the same schedule in plain MATLAB, the reference), `run_campaign`, `trim_hover`, `linearize_hover`, `trace_report`; plot set and 3D replay in `src/+viz` | Monte Carlo, controller comparison |

The complete set `x500_L1` does not pass all ten campaign cases yet (measured 2026-12-23 on 5b37af4, not flown in wind).
Three step cases fail: the steady roll and pitch error is 0.334 deg against a limit of 0.1 (FF-14) and the yaw rise time is 0.623 s against 0.6 (FF-16).
The roll and pitch error comes from the propeller level `gzFull` alone (0.025 deg with it at L0).
The yaw rise time needs `gzFull` and rotor `momentum` together (0.583 s and 0.493 s with one of them at L0); body drag is not a cause.
No case goes unstable. Issue [#227](https://github.com/TanDatEmb/uav-control-research/issues/227) tracks the fix; the default `x500_L0` is not affected.
`x500_L1` has not been flown in wind, because the mean wind in `config/` is 0.

Each fidelity level is an enum member.
[ADR-0006](docs/adr/0006-simulation-architecture.md) D77 requires that the level 0 choice of a swappable part gives the output from before the part existed, bit for bit.
[`tests/modelVariantTest.m`](tests/modelVariantTest.m) tests the model with its variants.

The Dashboard sliders act on the tunable parameters `k` of the open model, also under Fast Restart.
After loading the model, update the diagram once (Ctrl+D) or run it once; then every slider move acts.
Such a run is exploratory: `tools/run_flight.m` always takes `k` from `models.firstFlightSetup`, and the model is never saved with a moved slider.

## How it is built

Algorithms are functions and classes in `src/`; the model only wires them.
Every MATLAB Function block calls one `src/` function.
`run_loop` calls the same functions in the same order, so the two can be compared run for run.

```mermaid
flowchart LR
    S["scenario<br/>time, mass properties,<br/>wind noise, external wrench"] --> V["vehicle<br/>rotors, battery, air density, wind,<br/>drag, rigid body, ground contact"]
    V -- truth topics --> F["flight_stack<br/>ideal estimator, sequencer,<br/>controllers, allocator"]
    F -- actuator_outputs --> V
    V --> L[logging]
    F --> L
    S --> L
```

Rate groups: plant and rotors 0.25 ms; estimator, rate loop and allocator 2 ms; attitude loop 4 ms; position loop and sequencer 20 ms.
Frames, units and quaternion order are fixed in [ADR-0001](docs/adr/0001-foundation-decisions.md).
Topic names follow PX4 ([ADR-0004](docs/adr/0004-px4-naming-units.md)).
The controllers read estimate topics only.
Of the autopilot, only the ideal estimator reads the truth topics; the logger and the metrics read them too.

## Layout

| Path | Content |
|---|---|
| `icd/` | The interface contract: every signal that crosses a module boundary |
| `src/` | Algorithms as MATLAB packages (`+plant`, `+propulsion`, `+power`, `+env`, `+aero`, `+ctrl`, `+alloc`, `+estimator`, `+eval`, `+viz`, `+frames`, `+models`, `+util`) |
| `models/` | The Simulink model, one owner per file |
| `config/` | Vehicle, environment and scenario data as code |
| `tests/` | Unit, regression and model tests |
| `tools/` | `check`, model and dictionary builders, run tools, build tasks (`buildtool -tasks`); `tools/dev/` holds oracles and developer jobs that `check` does not need |
| `docs/` | The documents below |

Folders appear when their first content lands; do not create empty ones.

## Documentation

| If you want to | Read |
|---|---|
| see what is planned and when a milestone counts as done | [`docs/ROADMAP.md`](docs/ROADMAP.md) |
| understand the plant blocks, levels and equations | [`docs/PLANT_ARCHITECTURE.md`](docs/PLANT_ARCHITECTURE.md) |
| find out why something is built this way | [`docs/adr/`](docs/adr/): decisions, each with its reason and the cost of reversing it |
| see who owns a module and what it consumes and produces | [`docs/MODULES.md`](docs/MODULES.md) |
| check a number against its limit | [`docs/requirements.csv`](docs/requirements.csv) |
| work on the repo | [`CONTRIBUTING.md`](CONTRIBUTING.md), [`AGENTS.md`](AGENTS.md), [`docs/ADVISOR_REVIEW.md`](docs/ADVISOR_REVIEW.md) |

## Status

Milestones follow the PX4 flight stack: first flight (done), propulsion and power, environment and sensors, estimation,
commander and failsafes, experiment framework. The Simulink model is being finished first, as milestone "Simulink v1".
Acceptance lines: [`docs/ROADMAP.md`](docs/ROADMAP.md).

## License

BSD 3-Clause, see [LICENSE](LICENSE).
