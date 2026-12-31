# Changelog

Tags of the frozen Simulink model are `simulink-vX.Y.Z` on `release/X.Y` ([ADR-0007](docs/adr/0007-release-versioning.md)).

## simulink-v1.3.0

Released 2026-12-31. New features; the default flight and its reference data do not change, and nothing that a script or a log of v1.2 used is removed or renamed. The Owner tried the new windows and flights by hand before the last fix (#398); a look at every page and button of the finished UI: NOT RUN.

Tests: the full check passed, 1938 of 1938 tests, on the state before the last two fixes. These two (#395, #398) change only the "Vehicle configuration" window, `tools/vehicle_panel.m`, and nothing that a simulation computes. The tagged commit itself passed the quick check and the tests of that window, not the full check: an exception for this release that the Owner decided. The [GitHub Release](https://github.com/TanDatEmb/uav-control-research/releases) has the numbers.

**Added**
- "Tune gains", a window from the Project Shortcuts tab: every gain and limit of the PID cascade with the names, units and limits of PX4. A change acts at once, also during a flight. It loads and saves gain sets, flies a test step on the chosen axis and draws the response with rise time, overshoot and settling time (#356).
- "Vehicle configuration", a window from the same tab: mass, inertia, motor lag, command delay, motor tilt, ESC current limit and battery capacity for the next flight, with thrust-to-weight ratio and hover thrust computed from them. Own sets can be saved. It opens with the vehicle that is applied, and three lines say what the next Run flies, what is not applied yet and what is saved. No file in `config/` changes (#355, #395, #398).
- Another mass, motor lag, tilt, level or mission starts without building the blocks again: about 10 s in place of about 150 s (#354).
- Ready-made build files for the very first flight: `install_build_files` puts the file of the GitHub Release in place, and the first "Fly step" takes about 20 s in place of about 4 minutes. `pack_build_files` makes such a file (#380).
- Motor lag of 35 ms or 65 ms, `cfg.motor_params = "motor_params_lag_35ms"` or `"motor_params_lag_65ms"`, and a delay of 0 to 10 ms from the command to the ESC, `cfg.command_delay_s`. The default motor stays (#353, #357).
- Motor tilt of 0 to 5 deg for each rotor, `cfg.motor_tilt_deg`, which the allocator compensates, and a mounting error it does not know, `cfg.motor_tilt_error_deg`. 3 deg on all four motors gives about 1.8 times the yaw torque from hover (calculated). The default is 0 (#359).
- Tuned gain sets for the slower motor: `tuned_gains_lag_35ms`, and with 3 deg of tilt `tuned_setup_lag_35ms_tilt_3deg` and `tuned_setup_lag_65ms_tilt_3deg`. At 35 ms a position step of 1 m overshoots by 2 % and settles in 2.0 s; with the PX4 gains it is 19.5 % and 6.2 s. The PX4 gains stay the default (#361).
- `run_campaign(cases, 1, Setup=...)` flies the acceptance cases with a tuned setup and its own, tighter limits; the limits in `docs/requirements.csv` do not change (#357).
- Seven missions in the flight list of Settings: `mission_turns` with smoothed turns of 90 and 180 deg (#360), and `mission_axis_steps`, `mission_tilt_pulses`, `mission_coupled`, `mission_coupled_heavy`, `mission_pushes` and `mission_wind`, harder flights for every axis, pushes and wind (#371).
- "Control quality", a tab of the flight analysis window: average step response, overshoot, settling and tracking error of the rate, attitude, velocity and position loops from one flight (#370).
- `check(Mode="quick")`, a set of about 5 minutes that covers every module, and a table with the time of each test (#352).

**Fixed**
- The chapter links of the project home page and the live scripts open the file in MATLAB, not in the web browser (#369).
- Gains changed in the open model stay when another flight or level is chosen in Settings; before, the choice put the defaults back (#356).

**Changed**
- For scripts that read `p` from the model workspace: `p` is now a tunable `Simulink.Parameter`, not a struct; `tools/model_p.m` gives the struct. A struct written there by hand still works. `mc_pos_control` and `flight_sequencer` read the small constant `p_mode`, which follows `p` (#354).
- A mission has at most 64 segments; more is an error (#354).
- `eval.missionMetrics` also measures heading steps, several axes in one segment and holds (#371).
- The log of `run_flight` also holds the motor tilt, the rotor parameters and the name of the applied vehicle configuration (#359, #355).

**Known limits**
- The build files hold for MATLAB R2025b on Linux only. They were tried on one computer, with the repository at two places; Windows and other computers: NOT RUN. Without them the first flight builds every block, 3 to 4 minutes. The first mission after a waypoint flight builds 14 blocks once, about 1 minute; the file of the release holds these too (#380).
- In "Vehicle configuration" arm length and thrust constant are shown only (#355).
- In "Vehicle configuration" a motor lag longer than about 25 ms is refused at the motor level L1 (`dcMotor`), because the default motor is faster than that by itself; level L0 takes any lag. In a script, `motor_params_lag_35ms` reaches 35 ms at L1, because it also changes the winding resistance (#355, #353).
- "Fly step" uses a motor lag of 35 ms, for which the tuned set was made; Run in Simulink flies with the motor of the model. The setups with 3 deg of tilt are not in the list of "Tune gains"; use them with `run_campaign` or in a `cfg` (#356, #361).
- The motor lag of 35 ms is a fit to a published motor model, the one of 65 ms comes from a heavier quadrotor of 3.35 kg; neither was measured on an x500 (#353, #357).
- The phase margin of the tuned rate loop is not computed yet (#383).
- `modelRebuildTest` and one test of `projectTest` fail when a model test ran before them in the same MATLAB session; each passes in a session of its own (#389).
- The limits of v1.2.0 below still hold, among them the set value in the hover thrust chart (#358), wind presets without a menu in Settings (#336) and the three limits that `x500_L1` misses (#227).

## simulink-v1.2.0

New features; what a flight of v1.1 used keeps its name. The default flight changes, mainly at landing (see Changed). The tag message and the [GitHub Release](https://github.com/TanDatEmb/uav-control-research/releases) name the tested commit and the result of the full check. Owner look at the UI by clicks: NOT RUN.

**Added**
- Missions: one flight can hold several segments, each a position, velocity, acceleration or attitude setpoint, raw or, for a position, smoothed as by the goto interface of PX4. Settings lists `mission_step_responses` with the flights, and `eval.missionMetrics` measures the steps (#319).
- Airmode 1 and 2 of PX4 (`MC_AIRMODE`), chosen in Settings; the default stays 0. The new log signal `actuator_saturation` tells when a motor command is at a limit, and four lamps on the monitor show it (#318).
- Wind presets: Beaufort 0 to 7, light, moderate and severe turbulence, and the "1 - cosine" gust of MIL-F-8785C, with `env.windPreset`. All are off by default (#336).
- ESC telemetry as the PX4 topic `esc_status`: speed, voltage and battery-side current of each ESC every 20 ms, 2 ms late (temperatures: see the limits). It is on by default, can be turned off in Settings, and nothing in the loop reads it (#343).
- Hover thrust estimator as in PX4, always on: once its estimate is valid, the position controller and the land detector use it in place of the fixed `MPC_THR_HOVER`. The flight analysis and a chart on the charts page show the estimate; its parameters are in `config/ctrl/hover_thrust_params.m` (#58).
- "Getting started", a live script that leads through a first flight, its charts and a change of the model set from `x500_L0` to `x500_L1`: `examples/getting_started.m`, linked from the project home page (#102).
- The start charge of the battery is the tunable parameter `k.initial_state_of_charge`, so it can change without recompiling the model (#276).

**Fixed**
- Propeller level `bemt`: the shaft torque no longer holds the drag power that the motion of the vehicle supplies. The part taken off is 2.5 % of the old torque at 5 m/s and 9.9 % at 10 m/s, at hover speed. Hover, vertical flight and the other levels do not change (#345).
- The theory chapters in `docs/live/` are corrected and state where each formula holds; one symbol per quantity in chapters, code comments and `docs/PLANT_ARCHITECTURE.md` (#345).

**Changed**
- The default flight is no longer that of v1.1.1, because of the hover thrust estimator (#58). Landing is recognised earlier: 1.30 s after touchdown in place of 3.04 s, so the vehicle disarms at 39.62 s in place of 41.36 s. With a valid estimate the land detector, as in PX4, takes the thrust as low up to 60 % of the way from `MPC_THR_MIN` to the hover thrust; before it was 30 %. The position controller also uses the estimate: touchdown speed is 0.682 m/s in place of 0.712 m/s, and the position differs by up to 1.8 mm in height and 3.4 mm to the side. The reference data of the tests were recorded again for this flight; no tolerance changed.
- Version number: these differences are outside the tolerances of ADR-0006 D60, for which ADR-0007 D2 asks a MAJOR version. This release is 1.2.0 as an exception, because no ICD name or unit, logged signal name, config field, scenario or `run_loop` argument is removed or changed.
- For scripts that call `models.loopSetup`: the start charge moved from `p.battery_params` to `k`, and most start states left `ic`, because each block starts itself. The config field `initial_state_of_charge` stays (#276).
- The layout check of the model has no open row left. Block pairs that share a signal by tag are listed in `tools/layout_tag_pairs.m`; a new pair is a finding (#276, #349).
- `models/uav_first_flight.slx` is now the source on `main` too, so a version is cut from `main`; the old build script refuses to write into `models/` (#317).
- New README, contributing guide and issue forms (#339).

**Known limits**
- The hover thrust estimator runs on ideal acceleration without sensor noise, every 20 ms (PX4: 10 ms). It learns in the air only, more than 1 m above the height where the land detector last reported landed (#58).
- After a gain change without a new flight, or a run by script with its own gains, the hover thrust chart of the flight analysis can show the `MPC_THR_HOVER` of the open model, not the one of the flight. The flight curves are right (#358).
- Wind presets have no menu in Settings; set them through `cfg.environment`. Turbulence and gusts move past the vehicle with its speed through the air, so they are very slow in a hover without mean wind (#336).
- `esc_status`: the ESC temperature is NaN and the motor temperature is constant, because neither is modelled; the current is 0 with the L0 motor (#343).
- With airmode 1 or 2 a torque command on the ground raises the motors, as in PX4 (#318).
- The lamps of the motor limits are sampled at the rate of the monitor page and can miss a very short limit; the log has every sample (#318).
- Level `bemt` in wind across the rotor: with the ESC off, a rotor that comes from hover stops only below about 8.5 m/s of wind; at hover speed without tilt the shaft torque falls to zero near 32 m/s and is negative beyond. With `dcMotor` the rotor acceleration jumps at 50 rad/s while the torque is negative (`docs/PLANT_ARCHITECTURE.md` 7.2, #345).
- `x500_L1` misses three first-flight limits (#227).

## simulink-v1.1.1

Full check (grouped, 10 groups) passed on 10dc0ea, 1533 of 1533 tests; the tagged commit 0c4eaa1 has the same tree. Owner look at the UI by clicks: NOT RUN.

**Fixed**
- Analysis, replay and video show the last flight with the parameters it was flown with, also after a new choice in Settings (#322).
- "Greatest roll and pitch" in the analysis window counts every sample; it could miss a short peak between the drawn points (#322).
- The layout check refuses to read a file while another file of the same model name is loaded, instead of reading the loaded one (#322).
- Run no longer reports "Unable to evaluate expression 'k.flight_sequence.offset_m(3,2)'" for a flight that starts in the air: the two waypoint sliders are connected only when the flight has waypoints (#330).

**Changed**
- "Fly in real time" no longer stops for about 1.4 s at 0.25 to 0.5 s of flight: the work behind it (Simulink prepares its log at the first Dashboard tick) is done at t = 0, before the vehicle moves (#316, #249).
- A flight with stop time `inf` keeps the last 10 minutes of its log, the 4 kHz signals at 500 Hz (`in_contact`, which a lamp shows, from the start at 25 Hz), so memory and temporary files no longer grow by about 6.5 MB per second of flight. Every other flight logs as before (#316).
- Project home: a short first page and one live script per topic in `docs/live/`, each a chapter of theory with conventions, assumptions, derivation, a form for your own numbers and experiments that compare theory and model (#321).

## simulink-v1.1.0

Target: same flights and logs as v1.0.0 (L0 bit for bit), every page drawn to its target layout, and layout checks owned by the repo. All pages have landed; the known limits are below.

**Changed**
- Top page drawn to the target layout (#244); flight software split into six peer blocks (#245).
- Names shown on the canvas no longer carry `_g0` to `_g3` or `_prev`; log, bus and function-argument names keep them (#281).
- Replay runs in real time and the pages fit the window (#258, #259).
- The 3D view in a paced run draws only what it can afford and stays in real time after start-up (#249, see the hitch below).
- Every page drawn to its target: flight software, top, vehicle, physics, rotor group, wind, battery, experiment and monitor (#246 to #253). Gaps follow the length of the line names so no name runs into a tag, a port or a block (lint rule A4/A7 label room, ADR-0008).
- A flight longer than the 60 s wind noise table no longer stops with an index error: the table wraps (#260); a dev soak job runs an endless flight (`tools/dev/soak.sh`).
- Port order, parameter fields and the `hub_wrench` input of the function blocks (#276, first part).
- Own layout lint, ratchet gate and MAB report (ADR-0008, #242): `tests/layoutRatchetTest.m` fails when a page gets worse.

**Known limits**
- 49 layout rows stay on a named list in `tests/baselines/layout_moved.csv` (W6 tag pairs, I7 and I4 of the function blocks); the list may only shrink (#276).
- Chart pictures exported during a flight can miss some charts; the live screen was not checked.
- Start-up hitch: a paced run with signal logging on stalls about 1.4 s at 0.25 to 0.3 s of flight in about half the runs, then catches up (lag 0.06 s after 20 s). Only `SignalLogging off` removes it, and that drops `logsout`, so it is not the default (#249).
- MATLAB stopped once during a live run with a crash in the Dashboard observer (#260); the cause is unknown and an endless flight did not reproduce the exit.
- The full `check` needs MATLAB Coder (#111). Full check (grouped, 10 groups) passed on 08931f0, 1459 of 1459 tests; the tagged commit differs from it in documentation only. Owner look at the UI by clicks: NOT RUN.

## simulink-v1.0.0

First tag: the model `uav_first_flight.slx` with layout and checks, settings block and a chart per motor. Full check passed, 1239 tests.
