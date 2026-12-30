# Contributing

Thank you for your interest.
This page is for everyone who changes the repository, people and AI agents.
[`AGENTS.md`](AGENTS.md) holds the rules for every contributor; it wins where the two differ.

[Ways to help](#ways-to-help) · [Set up](#set-up) · [Make a change](#make-a-change) · [Tests](#tests-and-the-quality-gate) · [Add a module](#add-a-module) · [Writing documentation](#writing-documentation) · [Branches and releases](#branches-and-releases)

## Ways to help

| You want to | Do this |
|---|---|
| report something that is wrong | open a [bug report](https://github.com/TanDatEmb/uav-control-research/issues/new?template=bug.yml) with the version and the command that shows it |
| ask how something works | open a [question](https://github.com/TanDatEmb/uav-control-research/issues/new?template=question.yml) |
| propose a feature or a module | open a [feature request](https://github.com/TanDatEmb/uav-control-research/issues/new?template=feature.yml) before you write code |
| fix or add something | comment on the issue, wait until the maintainer says it is yours, then [make the change](#make-a-change) |

The repository is public.
Do not put local paths, user names, licence keys or data of an employer or another company in an issue or a commit.
Contributions are under the [BSD 3-Clause licence](LICENSE) of the project.

## Set up

You need MATLAB and Simulink **R2025b**, and Git.
No other add-on product is needed to fly or to run the tests.
The code-generation tests also need MATLAB Coder (Simulink Coder for two of them); without a licence `check` skips them, lists each with its reason and still passes.

Fork the repository on GitHub, then clone your fork:

```bash
git clone https://github.com/<your-account>/uav-control-research && cd uav-control-research
git config core.hooksPath .githooks
```

The hooks refuse a commit on `main` and a commit message that does not have the [expected form](#commits).
Start MATLAB in the repository folder; it opens the project.
Before you change anything, fly the model once to see that it works on your machine: "Open model" in the project shortcuts, then "Fly in real time" ([README](README.md#fly-it)).

## Make a change

`issue -> branch -> tests -> review -> pull request -> squash merge`

1. **Issue.** One issue is one branch and one pull request. It states the goal, the module and acceptance criteria that pass or fail.
2. **Branch** from `main` in its own worktree, named `<type>/<issue#>-<slug>`, for example `feat/12-quat-integrator`:

   ```bash
   git worktree add ../uav-control-research-<issue#> -b <type>/<issue#>-<slug> origin/main
   ```
3. **Tests first.** Write the test that fails, then the code. Keep the commits small.
4. **Run** the [affected tests](#tests-and-the-quality-gate).
5. **Pull request** against `main`, filled in from the template. Its title has the form of a commit message, because it becomes the squash commit.
6. **Review.** The maintainer reviews, and merges or authorizes an agent to merge.

From a fork you cannot set labels or milestones; the maintainer sets them, and the rigor tier.
If you cannot run MATLAB, write `check: NOT RUN` in the pull request and never paste output that you did not see.

Every pull request records a review by a second model ([`docs/ADVISOR_REVIEW.md`](docs/ADVISOR_REVIEW.md)).
The maintainer's agents run it before they push. For a pull request from a fork, the maintainer arranges it before the merge.

## Tests and the quality gate

There is no CI, so the tests run on your machine:

```bash
matlab -batch "addpath('tools'); check(Mode='affected')"   # the tests that your branch affects
matlab -batch "addpath('tools'); check(Mode='quick')"      # the quick set of every module, about 5 min
matlab -batch "addpath('tools'); check"                    # everything, 1.5 to 2 h
```

- Run the first one for every pull request, and paste its output. The quick run (`tools/quick_tests.m`) is for daily feedback. Only the full run can end with `CHECK PASSED`. Every run writes the time of each test, slowest first, to `results/test_times.csv` (a full run) or `results/test_times_<mode>.csv` (a short one).
- [`AGENTS.md`](AGENTS.md), "When to run `check`", says which changes also need the full run. If you cannot run it, say so; the maintainer can.
- `git add` new test files before you run `check`: it fails on an untracked file under `tests/`.
- Never loosen a test to make it pass. If a test looks wrong, say why in the pull request.

## Add a module

A module is a package of functions in `src/+<name>/` with one owner and a contract: what it consumes, what it produces and how often it runs.
[`docs/MODULES.md`](docs/MODULES.md) lists them, and the signals between them are the buses of [`icd/icd_buses.m`](icd/icd_buses.m).

### Agree first

A new package, a new bus, or a change to `icd/`, frames, units or the folder layout is a **decision**.
Open an issue, and wait for the maintainer to approve it before you write code.
The decision adds the row in `docs/MODULES.md` and, for `icd/`, updates an [ADR](docs/adr/) in the same pull request.

### Rules that every module follows

- The model only wires blocks. The algorithm is a function in `src/`, and `tools/run_loop.m` calls the same function.
- Frames, units and quaternion order are those of [ADR-0001](docs/adr/0001-foundation-decisions.md). Every conversion is in `src/+frames/`.
- Controllers, estimators and allocators never read the truth topics (`*_groundtruth`, `plant_state`). The one exception is `estimator.truthToEstimate`, which stands in until a real estimator exists ([ADR-0001](docs/adr/0001-foundation-decisions.md), D10).
- A function in the loop that keeps state takes it as an input and returns it: `[out, s] = f(in, s, p, dt)`. It has no global and no persistent variable.
- A function that runs in the loop must generate code, and a test compares the compiled result with MATLAB.
- A random source takes its seed from the scenario. The same seed gives the same bits.
- Names say what a thing does, not which vehicle it is for. Vehicle numbers live in `config/vehicle/`.

### Worked example: the flight mission

The flight mission ([issue #319](https://github.com/TanDatEmb/uav-control-research/issues/319), [pull request #325](https://github.com/TanDatEmb/uav-control-research/pull/325)) flies a list of segments, each with a position, velocity, attitude or acceleration setpoint.
It adds new files to the `ctrl` module and reaches every layer, so it shows the steps that a new module takes too.

| Step | What to write | In the mission |
|---|---|---|
| 1. Contract | the issue, the bus, the ADR, the row in `docs/MODULES.md` | bus `OffboardControlMode` in [`icd/icd_buses.m`](icd/icd_buses.m), [ADR-0004](docs/adr/0004-px4-naming-units.md) |
| 2. Inputs as data | the numbers, in `config/` | [`mission_step_responses.m`](config/scenario/mission_step_responses.m): eleven segments |
| 3. Check the inputs once | a function that runs before the simulation | [`ctrl.missionTable`](src/+ctrl/missionTable.m): arrays without `NaN`, error `ctrl:params` |
| 4. State and step | an `Init` function and a step function | [`ctrl.missionSetpointInit`](src/+ctrl/missionSetpointInit.m), [`ctrl.missionSetpoint`](src/+ctrl/missionSetpoint.m) |
| 5. Tests of the functions | behaviour, and the compiled code against MATLAB | [`ctrlMissionTest`](tests/ctrlMissionTest.m), [`ctrlMissionCodegenTest`](tests/ctrlMissionCodegenTest.m) |
| 6. Close the loop | the `run_loop` configuration, the setup and the block functions it shares with the model | [`mission_config`](tools/mission_config.m), [`models.loopSetup`](src/+models/loopSetup.m), [`models.flightSequencerStep`](src/+models/flightSequencerStep.m), [`models.positionControlStep`](src/+models/positionControlStep.m) |
| 7. Judge the flight | metrics and limits | [`eval.missionMetrics`](src/+eval/missionMetrics.m), [`loopMissionTest`](tests/loopMissionTest.m) |
| 8. Wire the model | the block table, the `.slx`, and a test that the model equals `run_loop` | [`models.firstFlightSchedule`](src/+models/firstFlightSchedule.m), [`modelMissionTest`](tests/modelMissionTest.m) |

Each step of the loop follows the same pattern.
The table is checked once, the state is created once, and the step function is called at its rate, here 50 Hz:

```matlab
m = ctrl.missionTable(mission.arm_time_s, mission.segments);   % once, before the flight
s = ctrl.missionSetpointInit(p);                               % once
[traj_sp, att_sp, offboard_control_mode, actuator_armed, s] = ...
    ctrl.missionSetpoint(lpos, land_detected, s, p, m, 0.02);  % every 20 ms
```

Three choices in this example are worth copying:

- **The default does not change.** A flight without a mission gives the same log bit for bit as before, and a test shows it.
- **Limits come before the first run.** `loopMissionTest` states where each limit comes from: a simple model of one axis, or [`docs/requirements.csv`](docs/requirements.csv). No limit is read off the result.
- **Bad input is an error.** A segment that does not start on a 20 ms tick stops the run with `loop:config`, and is not rounded.

Run the tests of the functions and of the closed loop:

```bash
matlab -batch "addpath('tools'); assertSuccess(runtests({'tests/ctrlMissionTest.m', 'tests/loopMissionTest.m'}))"
```

### A new block in the model

`run_loop` and the model share one table of blocks, [`models.firstFlightSchedule`](src/+models/firstFlightSchedule.m): a row per block with its rate, inputs, outputs and call.
A new block needs its row there **and** the block in `models/uav_first_flight.slx`, edited in the Simulink window or by MATLAB commands on the file.
The model is never built again from a script ([ADR-0006](docs/adr/0006-simulation-architecture.md) D80).
A binary file cannot be merged, so only one pull request at a time changes it, and the file has an owner ([`docs/MODULES.md`](docs/MODULES.md)).
Before the first edit of the `.slx`, check that no open pull request changes it, then push your first commits and open a draft pull request.

## Writing documentation
Rules for README, ROADMAP, `docs/` and the help text of tools. Learned from the READMEs and guides of MuJoCo, JAX, the Anthropic and
OpenAI SDKs, ROS 2 and PX4.
1. **First screen:** what it is, who it is for, what works and how to run it, before any background.
2. **One command that runs.** Show it as a copy-paste block, with the time it takes where that is measured.
3. **Keep the kinds of text apart:** how to do it (README, CONTRIBUTING), reference (`icd/`, `docs/MODULES.md`, `docs/requirements.csv`),
   design (`docs/PLANT_ARCHITECTURE.md`), plan (`docs/ROADMAP.md`), reasons for a choice (`docs/adr/`).
   Link to the other kinds; do not copy them.
4. **Say what does not work.** A status table of what exists has a "Not yet" column. A feature on an open branch is not documented as present.
5. **A measured number carries its date and what it ran on** (or the issue that has them). A value that is an estimate or a prediction says so.
6. **Short, active sentences,** one idea each. Spell out an abbreviation at first use. One word for one thing within a document.
7. **A picture when it saves a paragraph:** a diagram of the signal flow, a plot of a flight.
   A plot comes from a run or a script that its caption names. It stays under 500 KB (SVG for diagrams, PNG for plots) and its file name says what it shows.
   A Mermaid block is fine for a block diagram.
8. **Layout:** one `#` title, sentence-case headings, tables for lists of parallel facts, code in fenced blocks with a language tag.
   Start each sentence of new text on its own line, so that a diff shows what changed.
9. **Docs synced:** a PR that changes behaviour updates the documents that describe it (`AGENTS.md`, "Labels, milestone and document sync").

## Commits

`type(scope): summary`, at most 72 characters, imperative.
Types: `feat fix docs refactor test chore perf`.
Scopes: `plant propulsion power env aero sensors estimator ctrl alloc nav commander logger icd models eval viz frames util tools docs`.
A new module adds its scope here; the maintainer adds its `module:<name>` label.

## Branches and releases

| Branch or tag | Rule |
|---|---|
| `main` | development. Changes arrive by pull request, as one squash commit. |
| `release/X.Y` | the stable branch of a version. Fixes only, by pull request; no direct commits. |
| `simulink-vX.Y.Z` | the tag of one release of the model, made on `release/X.Y`, with notes on [GitHub Releases](https://github.com/TanDatEmb/uav-control-research/releases). A tag never moves. |

Only the newest version gets fixes.
[ADR-0007](docs/adr/0007-release-versioning.md) says which number a release raises.
[`docs/ROADMAP.md`](docs/ROADMAP.md) says what comes next.

## Maintainer notes

- Labels, milestones and the "docs synced" line: [`AGENTS.md`](AGENTS.md), "Labels, milestone and document sync".
- Every issue carries an estimate (h). For tasks the owner does personally, record the actual (h) in the pull request, compare weekly and adjust the next estimates.
- A decision is an issue labelled `decision`; the ADR is written or updated, the owner approves, then it is implemented. No `vN` file names: git history is the version.
- Weekly (about 10 minutes): close abandoned pull requests, branches and worktrees (`git worktree prune`), and check that open issues still map to the current milestone.
