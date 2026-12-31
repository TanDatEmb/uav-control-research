# Roadmap

State on 2026-12-31.
Acceptance lines are below; the full issue list of each milestone is on GitHub.

| Milestone | State | What it adds |
|---|---|---|
| M0 Foundation, M1 Plant skeleton, First flight | done | repo and gate, rigid body with ground contact, a PX4-style cascade that takes off, holds and lands |
| Simulation platform | in progress | faster `check`, plots and replay, shared flights between tests |
| Simulink v1 | `simulink-v1.3.0` on `release/1.3`, first priority | one Simulink file that opens and runs like a MathWorks example; 1.2 adds missions, airmode, wind presets, ESC telemetry and a hover thrust estimator; 1.3 adds windows for gains and vehicle, changes without a new build, slower motors with tuned gains, motor tilt and a control quality page ([changelog](../CHANGELOG.md)) |
| M2 Propulsion and power | in progress | propeller, motor, ESC, rotor and battery levels |
| M3 Environment and sensors | in progress | atmosphere, wind, drag, then sensors |
| M4 Estimation and sensor-based flight | not started | estimator on sensor data |
| M5 Commander, flight modes and failsafe | not started | mode logic, failsafes, failure injection, SITL comparison |
| M6 Experiment framework | not started | batch runs, Monte Carlo, controller comparison |

Rule: a milestone is done only when every acceptance line passes. Numeric targets are **initial**:
calibrate them in the first issue of the milestone, then freeze them. Every acceptance line is checked by
at least one test; parameter sources and explained differences are checked in the PR review.
Section names are the GitHub milestone titles; the full issue list of each milestone is kept on GitHub.
Order follows the PX4 flight stack: vehicle and sensors, estimation, commander and modes, then experiments. When a
milestone passes, the Owner approves a version tag; First flight gets `v0.1.0`. The tag message names the head SHA and the
test count of the full `check` that ran on it.
Frozen models are tagged `simulink-vX.Y.Z` on `release/X.Y`, the stable branch of that minor version; `main` keeps `vX.Y.Z`. MAJOR, MINOR and PATCH rules: ADR-0007.
Next Simulink versions (Owner, 2026-12-31): first the support functions around the flights, finished before 1.5, such as one window with tabs for the settings and
missions with a helix and a figure of eight; after 1.5 sensor noise and vibration (M3); then 2.0 with a new controller.
Old to new (2026-12-22): the tooling issues of First flight (ADR-0006 bundles P6, P7) are now Simulation platform, and P3, P4 and P8 are Simulink v1 (until 2026-12-23: Simulink model);
M4 "Basic autopilot" and M5 "PX4-style structure" have new names; failure injection moved from M6 to M5. The numbers M2 to M6
keep their meaning, so "M3", "M4", "M5" and "M6" in the ADRs, `icd/` and `config/` stay valid.
Out of scope until M2 passes: Model Reference, Monte Carlo, failure injection, App Designer. Fidelity levels are enums, dispatched in code by `run_loop` and through Variant Subsystems in the model (ADR-0005 D31, ADR-0006 D77).

## M0 Foundation
- Repo bootstrapped from this pack; ruleset on.
- MATLAB Project (`.prj`, R2025b) with startup that adds `tools/` to the path and runs `tools/build_dictionary.m`
  (generates the `.sldd` from `config/` + `icd/`).
- `run_experiment(config)` stub runs a 1-line plant and returns a result struct (since M1 it runs the rigid-body plant at 0.25 ms).
Accept: fresh clone -> open project -> `matlab -batch "check"` passes; one command runs one simulation.

## M1 Plant skeleton
Quad X, ground truth only.
- 6-DOF rigid body, quaternion, Quad X geometry, static thrust/torque, `src/+frames/`.
- Ground contact (stiff spring-damper or floor constraint) so a disarmed vehicle rests at t = 0; verify stability
  with ode4 at 0.25 ms (a stiff contact may force a smaller step: decide by ADR if it does).
Accept (initial targets):
- Disarmed on the ground: stays at rest (|v| < 1e-6 m/s) for 10 s.
- Free-fall: z(t) matches 0.5·g·t² within 1e-6 relative over 5 s.
- Hover with T = m·g: position drift < 1e-6 m over 10 s.
- Torque-free rotation: |q| = 1 within 1e-9 and |angular momentum| conserved within 1e-6 relative over 10 s.
- Changing mass/inertia in `config/vehicle/` changes the response with no model edit.
- Step convergence: the same scenario at 0.25 ms and 0.125 ms differs by less than 1e-6 m in position, 1e-7 in
  quaternion and 1e-7 rad/s in body rate over 60 s.

## First flight
Vertical slice, after M1 and before M2. A quad flies under a PX4-style cascade early; realism arrives later as drop-in replacements that need no controller edits (decision #19, Owner approved 2026-12-18; conventions: ADR-0002).
- Ideal estimator `estimator.truthToEstimate` in `src/+estimator/` (ADR-0004, Owner answer Q3): builds `vehicle_local_position`, `vehicle_attitude`, `vehicle_angular_velocity` and `vehicle_acceleration` from the `*_groundtruth` topics, with PX4's gyro filters; it is the only allow-listed truth reader besides `+eval` and `+plant` (`check` step 4). The sensor buses stay unused until M3, which adds real sensors; M4 replaces the estimator.
- Propulsion: the rotor group at L0 (gz hover parity), `actuator_outputs` (rad/s) through the five rotor stages of `src/+propulsion` (one row of the schedule table each) and `plant.wrenchSum` (motor order D18; #85, ADR-0005). M2 adds levels (`docs/PLANT_ARCHITECTURE.md`).
- Cascaded controllers as in PX4 (ADR-0002 D19): rate loop 500 Hz, attitude loop 250 Hz, then velocity and position loops; geometry-based Quad X allocator (`vehicle_torque_setpoint` and `vehicle_thrust_setpoint` -> `actuator_motors`, motor order D18).
- One runnable top-level `.slx` wiring plant, L0 propulsion, ideal estimator, controllers and allocator. It needs an owner row in `docs/MODULES.md` (AGENTS rule 6) and a `decision` issue; the same issue covers the wider `ctrl` scope (velocity and position loops, sample times as integer multiples of 0.25 ms per D6) and any new setpoint bus in `icd/`.
- Stand-ins keep the ICD bus interfaces, so M2 (propulsion) and M4 (estimator) replace them without controller edits.
Accept (#57: gates from the predictions of D-3, B-3 and #57, never from measured output; frozen, never loosened to pass). `tests/firstFlightAcceptanceTest.m` runs them in `check` with the PX4 default gains and the `x500_corrected` profile, ode4 at 0.25 ms. Rise is 10-90 %, overshoot peak over final, settling the last time outside the 2 % band, steady state the mean of the last 2 s (`src/+eval/`). The full flight runs through `models/uav_first_flight.slx`; the in-air scenarios start at trim and run through `tools/run_loop.m`, which the model matches (#56, #99). The limits with their FF-xx IDs are in `docs/requirements.csv` (`tools/trace_report.m` lists the tests of each); `tools/run_campaign.m` flies the set of `config/scenario/first_flight_cases.m` on the model.
- Full flight, position steps: 2 m north settling <= 9 s, overshoot <= 20 %; 0.5 m up settling <= 5.2 s, overshoot <= 5 %.
- Full flight, touchdown: vertical speed at the first foot contact <= 0.8 m/s, landed within 4 s of it, scenario end 45 s.
- Full flight, motors: commands in [0.05, 0.95] in the holds, fewer than 5 % saturated samples in flight. The run time is logged, not limited (FF-10 dropped by the Owner, #207).
- Roll and pitch step of 10 deg, each axis: rise <= 0.5 s, settling <= 1.1 s, overshoot <= 10 %, steady-state error <= 0.1 deg, cross-axis peak <= 0.5 deg.
- Yaw step of 10 deg: rise <= 0.6 s, settling <= 6.4 s, overshoot <= 53 % (1.3 x the prediction with the PX4 default gains), steady-state error <= 0.2 deg, roll and pitch coupling <= 0.5 deg.
- Attitude steps run at constant hover thrust with the position loops open; the altitude change is reported, not gated.
- Trim hover, 30 s at the exact hover thrust, position loop open: position within 1e-3 m, attitude within 0.05 deg (catches trim, thrust and gravity sign, frame and integration-drift bugs, not feedback stability or tuning).
- Force and torque impulse in position hold (1 N forward, 1 N up and 0.1 N m roll for 0.2 s): back within 0.01 m by 5 s after the impulse and staying within it.
- Hover with +10 % mass: enabled by #33 option A (mass factor 1.1 on the `MassProperties` bus, controllers keep the nominal mass, ADR-0006 D57); position hold from the nominal trim, 20 s: largest deviation <= 0.21 m, within 0.01 m from 10.3 s on (1.3 x the prediction of #99: 0.160 m, 7.85 s).

## M2 Propulsion and power
- Rotor group levels L1 to L3: propeller gz full parity (#59), BEMT (#60) and tables C_T(J), C_P(J) (#155), DC motor and ESC governor (#86), rotor momentum on the body (#87), ESC duty map (#88); battery levels (#61). Design: `docs/PLANT_ARCHITECTURE.md`.
- Each level is an enum member or logical switch in code with a test that L0 output is unchanged (ADR-0005 D31, D34).
Accept: thrust and motor speed limited by command, voltage and rate limits; energy and power computed;
parameters trace to a datasheet or a thrust-stand/flight log (state which); a flight with voltage sag passes the gates set with the battery (#61).
Needs: #97 for the battery (#61) only; the rotor levels do not wait (ADR-0006 D50).

## Simulink v1
Runs beside First flight and M2. M3 and the battery (#61) wait for #97 only, not for the whole milestone.
One Simulink model that a researcher reads and tunes block by block. The core math is our own code in `src/` (ADR-0006 D75).
In order: decisions (#151), one schedule table and the hierarchy of small blocks (#97), Variant Subsystems (#152), shortcut groups
that load vehicle, environment, mission and controller sets (#102), one parameter source with Fast Restart and the Dashboard
(#98), live scripts (#102).
Then the `.slx` became the source (ADR-0006 D80, #199, on `main` since #317) and is finished by direct edits: layout, description
and icons (#200), one settings block (#201), scopes (#202), one walkthrough "Getting started" (#102); acceptance and tag #203.
Accept:
- The top canvas shows the six blocks of ADR-0006 D43; no block combines two physical steps (D76).
- Every line that crosses a subsystem is named and the display settings are as in ADR-0006 D78 (the tests of D80 rule 2).
- Every swappable part is a Variant Subsystem whose choice a shortcut sets (a vehicle profile that differs only in values is a config set); with the L0 choices the output is bit for bit the
  output before the change (D77).
- The model matches `tools/run_loop.m` within the #56 split 1a-1d tolerances (ADR-0006 D60). #94 is merged, but model and `run_loop` are not bit for bit (`tests/modelEquivalenceTest.m`), so the D60 tolerances apply.
- A tunable parameter `k` changed under Fast Restart is applied: bit for bit the result of a run without Fast Restart
  (ADR-0006 D52).
- A Dashboard knob changes a tunable `k` during a run (D79).
- The walkthrough "Getting started" (`examples/getting_started.m`) runs in `matlab -batch`. The theory chapters of `docs/live/` take the place of one walkthrough per stage (#102).
- From a fresh clone of the release branch: open the project, open the model, press Run, and the first flight takes off, lands and disarms (#203).
- `check` passes on MATLAB and Simulink only.

## Simulation platform
Runs beside First flight and M2. The tooling around the model (ADR-0006): faster `check` (#100), plots and replay (#101).
Accept:
- `check` passes in a fresh MATLAB session (#109) and on a machine without a Coder licence (#111).

## M3 Environment and sensors
Atmosphere density (ISO 2533, #119), wind/turbulence and quadratic body drag (Dryden and `quadraticDrag` are on `main`, #63; linear rotor drag is propeller L1 in M2), IMU/GNSS/baro/mag with own sample times, noise, bias, delay, dropout.
Accept: each sensor passes its statistics test; sensors read truth, autopilot never does (the first-flight ideal estimator is the one allow-listed exception); with the other levels unchanged, zero wind gives bit for bit the result of the wind level off.
Needs: #97.

## M4 Estimation and sensor-based flight
Estimator (attitude, position and velocity) replacing the first-flight stand-in estimator (the controllers and allocator exist since first flight), position controller refinements.
The first acceptance run uses the PX4 default gains (#122). Retuning (#121) follows only if that run fails.
Accept: attitude step and hover-in-wind scenarios pass metric thresholds with sensor data only; the gates come from
a prediction, never from measured output.
Needs: M3.

## M5 Commander, flight modes and failsafe
Commander/modes (code transition table and a generated state diagram, ADR-0006 D42), navigator, failsafe, failure injection, parameters, logger with PX4 ULog topic names (#139).
Accept: every mode change and every failsafe has a passing scenario test; log comparison against PX4 SITL on one shared
scenario (#68, after #139), differences explained.
Needs: M4, #59 (SITL comparison), #61 (battery failsafe; the battery levels are on `main`). Failure injection also waits for all of M2 (scope rule above).

## M6 Experiment framework
Batch runs (`parsim`), Monte Carlo, controller comparison, regression baselines.
Accept: one command reproduces a comparison table from versioned configs; the same seed gives the same table.
Needs: M5, #98 (Fast Restart for large batches), #99.
