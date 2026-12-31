# uav-control-research

A multirotor flight simulator in MATLAB and Simulink with a PX4-style autopilot, built for control research.
Open the model, click "Fly in real time" and watch a quadcopter take off, hold, move and land, with live gauges and a 3D view.

![The flight monitor: attitude, height, motor speeds, position, power and sliders for the controller](docs/assets/simulink_monitor_flight.png)

[Fly it](#fly-it) · [Versions](#versions-and-branches) · [Releases](https://github.com/TanDatEmb/uav-control-research/releases) · [Guide](docs/SIMULINK_GUIDE.md) · [What it models](#what-it-models) · [How it is built](#how-it-is-built) · [Docs](#documentation) · [Roadmap](docs/ROADMAP.md) · [Changelog](CHANGELOG.md) · [Contributing](CONTRIBUTING.md)

Needs MATLAB and Simulink **R2025b** (that exact release). Reference vehicle: the PX4 gz x500.

## Fly it

```bash
git clone -b release/1.3 https://github.com/TanDatEmb/uav-control-research && cd uav-control-research
```

This clones the stable branch; [Versions and branches](#versions-and-branches) lists the others.

New here? After step 1, the live script [`examples/getting_started.m`](examples/getting_started.m) takes you through a first flight, its charts and a change of one setting.

1. Start MATLAB in the repository folder. It opens the project.
2. In the Project Shortcuts tab press "Open model".
3. On the top page click "Fly in real time". A 3D window follows the quadcopter.
4. Click "Open the monitor" to see the gauges and sliders while it flies.

On a desktop start the project opens the live script [`docs/project_home.m`](docs/project_home.m); its button opens the model. It links to the chapters in [`docs/live/`](docs/live), one live script per topic: conventions and assumptions, theory, a form for the numbers of any vehicle (empty fields are read from `config/`), and experiments that compare the theory with the model. The "Project home" shortcut opens the page again, "Home at start on/off" (or `open_project_home("off")`) turns the opening at start off.

The [Simulink guide](docs/SIMULINK_GUIDE.md) shows the pages, the sliders and how to change the flight.

![The top page of the model: flight software, simulated world and what you look at](docs/assets/simulink_top_readme.png)

The top page has four coloured areas.
Blue is the flight software (the autopilot), orange the simulated world (the vehicle and its air), green the experiment (the mission and the wind) and grey what you look at: the monitor during the flight, the charts during and after it.

The monitor (the picture at the top) shows the flight as it happens.
After the flight the charts page shows every signal of the run on one time axis:

![The charts page: position, velocity, attitude, rates, commands, motor speeds and battery over the 45 s flight](docs/assets/simulink_charts.png)

Without the desktop, the same flight and the ten acceptance cases:

```bash
matlab -batch "addpath('tools'); flight = fly_case('first_flight'); disp(flight.log.sim_time_s)"
matlab -batch "addpath('tools'); results = run_campaign(); disp(results(:, {'name','pass','wall_s'}))"
```

The first command prints the wall-clock seconds the run took, not the simulated time.
The cases are in [`config/scenario/first_flight_cases.m`](config/scenario/first_flight_cases.m), their limits in [`docs/requirements.csv`](docs/requirements.csv). `run_campaign(cases, 1, Setup="tuned_setup_lag_35ms_tilt_3deg")` flies a tuned setup of `config/ctrl` and takes its own limits from `config/scenario/limits_<setup>.m`; the file above is unchanged.

## Versions and branches

| Name | What it is | Use it to |
|---|---|---|
| `release/X.Y`, now `release/1.3` | the stable branch of a version; it takes fixes only, through pull requests | fly and study the model |
| `simulink-vX.Y.Z` (tag) | one released state of `release/X.Y`; a tag never changes | reproduce a result |
| `main` | development of the next version; it can change at any time | contribute, or try new features |

Each release has notes on the [Releases](https://github.com/TanDatEmb/uav-control-research/releases) page, and [`CHANGELOG.md`](CHANGELOG.md) lists what changed.
Only the newest version gets fixes, so update before you report a problem.
The version numbers follow [ADR-0007](docs/adr/0007-release-versioning.md).

New in version 1.3: windows to [tune the gains](docs/SIMULINK_GUIDE.md#tune-the-gains) and [set up the vehicle](docs/SIMULINK_GUIDE.md#set-up-the-vehicle), changes of mass, motor, level or mission without a new build, slower motors with tuned gain sets, motor tilt, harder missions and a control quality page.

## What it models

Parts of the plant come in fidelity levels.
Level 0 is the default flight; the sets `x500_L0`, `x500_L1` and `x500_L2` in [`tools/variant_sets.m`](tools/variant_sets.m) choose a level for every part at once.

| Part | L0 | L1 | L2 |
|---|---|---|---|
| Propeller | simple thrust and torque | full force and moment | blade element |
| Air density | sea level | by altitude | by altitude |
| Wind | constant | turbulence | turbulence |
| Body drag | none | quadratic | quadratic |
| Motor and ESC | first-order lag | DC motor with speed governor | DC motor with speed governor |
| Battery | ideal source | resistance | equivalent circuit |
| Rotor body | reaction torque only | speed change and gyroscopic moment | speed change and gyroscopic moment |

The rigid body, the ground contact and the PX4-style controllers (rate, attitude, position, takeoff and landing, control allocation) have one level.
Not yet: sensors, a real estimator, commander and failsafes, terrain.
Names, switches and equations are in [`docs/PLANT_ARCHITECTURE.md`](docs/PLANT_ARCHITECTURE.md).

The L0 flight passes all ten acceptance cases. `x500_L1` passes seven: three step cases miss their limits because of the propeller model and the rotor momentum, and none goes unstable.
Details and the fix: issue [#227](https://github.com/TanDatEmb/uav-control-research/issues/227).

## How it is built

Algorithms are functions and classes in `src/`; the model only wires them.
Every MATLAB Function block calls one `src/` function, and `run_loop` calls the same functions in the same order, so the two can be compared run for run.
Frames, units and quaternion order are fixed in [ADR-0001](docs/adr/0001-foundation-decisions.md), topic names follow PX4 ([ADR-0004](docs/adr/0004-px4-naming-units.md)).
The controllers read estimate topics only.

`models/uav_first_flight.slx` is the source of the model: it is edited directly, in the Simulink window or by MATLAB commands, and never rebuilt ([ADR-0006](docs/adr/0006-simulation-architecture.md) D80).
The script it once came from, `tools/build_first_flight_model.m`, is kept as a record.

## Layout

| Path | Content |
|---|---|
| `icd/` | The interface contract: every signal that crosses a module boundary |
| `src/` | Algorithms as MATLAB packages |
| `models/` | The Simulink model, one owner per file |
| `config/` | Vehicle, environment and scenario data as code |
| `tests/` | Unit, regression and model tests |
| `tools/` | `check`, run tools, build tasks (`buildtool -tasks`); `tools/dev/` holds oracles and developer jobs that `check` does not need |
| `docs/` | The documents below |

## Documentation

| If you want to | Read |
|---|---|
| make a first flight step by step | [`examples/getting_started.m`](examples/getting_started.m) |
| fly the model and read its pages | [`docs/SIMULINK_GUIDE.md`](docs/SIMULINK_GUIDE.md) |
| see what is planned and when a milestone counts as done | [`docs/ROADMAP.md`](docs/ROADMAP.md) |
| understand the plant blocks, levels and equations | [`docs/PLANT_ARCHITECTURE.md`](docs/PLANT_ARCHITECTURE.md) |
| find out why something is built this way | [`docs/adr/`](docs/adr/): decisions, each with its reason and the cost of reversing it |
| see who owns a module and what it consumes and produces | [`docs/MODULES.md`](docs/MODULES.md) |
| check a number against its limit | [`docs/requirements.csv`](docs/requirements.csv) |
| work on the repo or add a module | [`CONTRIBUTING.md`](CONTRIBUTING.md), [`AGENTS.md`](AGENTS.md), [`docs/ADVISOR_REVIEW.md`](docs/ADVISOR_REVIEW.md) |

## Status

Milestones follow the PX4 flight stack: first flight (done), propulsion and power, environment and sensors, estimation, commander and failsafes, experiment framework.
The Simulink model is being finished first, as the versions of the GitHub milestones ([`docs/ROADMAP.md`](docs/ROADMAP.md)).

## Get help and contribute

[Open an issue](https://github.com/TanDatEmb/uav-control-research/issues/new/choose) to report a bug, ask a question or propose a feature.
To change code or documents, read [`CONTRIBUTING.md`](CONTRIBUTING.md) first; it has a worked example of adding a module.

## License

BSD 3-Clause, see [LICENSE](LICENSE).
