# uav-control-research

MATLAB/Simulink UAV simulation and autopilot research platform: configurable multirotor plant with
realistic propulsion, power, sensors and disturbances, then a PX4-style autopilot (no embedded build).

Status: first flight is done (plant, rotor group, PX4-style cascade, one top-level model built from a schedule table). On top of it, wired in the model with levels switched by Variant Subsystems: propeller, atmosphere, Dryden wind and body drag, and tunable `k` parameters. Only as functions, not yet wired: motor and ESC speed governor, battery. Plan and acceptance criteria: [`docs/ROADMAP.md`](docs/ROADMAP.md).
Standard: **MATLAB R2025b** (everyone, exact release).

## Start
```
git clone https://github.com/TanDatEmb/uav-control-research && cd uav-control-research
git config core.hooksPath .githooks
matlab -batch "addpath('tools'); check"
```

## Where things live
| Path | Content |
|---|---|
| `icd/` | Interface contract (single source of truth for all inter-module signals) |
| `src/` | Algorithms as MATLAB packages (code-first) |
| `models/` | `.slx` wiring only, one owner each |
| `config/` | Vehicle and scenario data as code |
| `tests/` | Unit and regression tests |
| `tools/` | `check.m` local quality gate, dictionary and model builders, `run_loop`, `run_flight`, hover trim and linearization; build tasks (`buildtool -tasks`); `tools/dev/` test oracles and developer jobs outside `check` |
| `docs/` | ADRs, module table, roadmap, plant architecture (fidelity levels), requirement limits (`requirements.csv`), advisor review protocol |

Folders appear when their first content lands; do not create empty ones.

## Working here
Roles: owner decides and merges, implementer builds, an independent advisor reviews every push.
Read [`AGENTS.md`](AGENTS.md) (rules for everyone, agents included) and [`CONTRIBUTING.md`](CONTRIBUTING.md).
