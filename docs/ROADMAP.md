# Roadmap

Rule: a milestone is done only when every acceptance line passes. Numeric targets are **initial**:
calibrate them in the first issue of the milestone, then freeze them.
Out of scope until M2 passes: Model Reference, Monte Carlo, fault injection, App Designer. Fidelity levels are enums dispatched in code, not Variant Subsystems (ADR-0005 D31).

## M0 Foundation
- Repo bootstrapped from this pack; ruleset on.
- MATLAB Project (`.prj`, R2025b) with startup that adds `tools/` to the path and runs `tools/build_dictionary.m`
  (generates the `.sldd` from `config/` + `icd/`).
- `run_experiment(config)` stub runs a 1-line plant and returns a result struct (since M1 it runs the rigid-body plant at 0.25 ms).
Accept: fresh clone -> open project -> `matlab -batch "check"` passes; one command runs one simulation.

## M1 Plant skeleton (Quad X, ground truth only)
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

## First flight (after M1, before M2): vertical slice
A quad flies under a PX4-style cascade early; realism arrives later as drop-in replacements that need no controller edits (decision #19, Owner approved 2026-12-18; conventions: ADR-0002).
- Ideal estimator `estimator.truthToEstimate` in `src/+estimator/` (ADR-0004, Owner answer Q3): builds `vehicle_local_position`, `vehicle_attitude`, `vehicle_angular_velocity` and `vehicle_acceleration` from the `*_groundtruth` topics, with PX4's gyro filters; it is the only allow-listed truth reader besides `+eval` and `+plant` (`check` step 4). The sensor buses stay unused until M3, which adds real sensors; M4 replaces the estimator.
- Propulsion: the rotor group at L0 (gz hover parity), `actuator_outputs` (rad/s) through `propulsion.rotorStep` (in `run_loop`: `propulsion.rotorArrayStep`) and `plant.wrenchSum` (motor order D18; #85, ADR-0005). M2 adds levels (`docs/PLANT_ARCHITECTURE.md`).
- Cascaded controllers as in PX4 (ADR-0002 D19): rate loop 500 Hz, attitude loop 250 Hz, then velocity and position loops; geometry-based Quad X allocator (`vehicle_torque_setpoint` and `vehicle_thrust_setpoint` -> `actuator_motors`, motor order D18).
- One runnable top-level `.slx` wiring plant, L0 propulsion, ideal estimator, controllers and allocator. It needs an owner row in `docs/MODULES.md` (AGENTS rule 6) and a `decision` issue; the same issue covers the wider `ctrl` scope (velocity and position loops, sample times as integer multiples of 0.25 ms per D6) and any new setpoint bus in `icd/`.
- Stand-ins keep the ICD bus interfaces, so M2 (propulsion) and M4 (estimator) replace them without controller edits.
Accept (#57: gates from the predictions of D-3, B-3 and #57, never from measured output; frozen, never loosened to pass). `tests/firstFlightAcceptanceTest.m` runs them in `check` with the PX4 default gains and the `x500_corrected` profile, ode4 at 0.25 ms. Rise is 10-90 %, overshoot peak over final, settling the last time outside the 2 % band, steady state the mean of the last 2 s (`src/+eval/`). The full flight runs through `models/uav_first_flight.slx`; the in-air scenarios start at trim and run through `tools/run_loop.m`, which the model matches (#56, #99). The limits with their FF-xx IDs are in `docs/requirements.csv` (`tools/trace_report.m` lists the tests of each); `tools/run_campaign.m` flies the set of `config/scenario/first_flight_cases.m` on the model.
- Full flight, position steps: 2 m north settling <= 9 s, overshoot <= 20 %; 0.5 m up settling <= 5.2 s, overshoot <= 5 %.
- Full flight, touchdown: vertical speed at the first foot contact <= 0.8 m/s, landed within 4 s of it, scenario end 45 s.
- Full flight, motors and time: commands in [0.05, 0.95] in the holds, fewer than 5 % saturated samples in flight, run time < 2 min.
- Roll and pitch step of 10 deg, each axis: rise <= 0.5 s, settling <= 1.1 s, overshoot <= 10 %, steady-state error <= 0.1 deg, cross-axis peak <= 0.5 deg.
- Yaw step of 10 deg: rise <= 0.6 s, settling <= 6.4 s, overshoot <= 53 % (1.3 x the prediction with the PX4 default gains), steady-state error <= 0.2 deg, roll and pitch coupling <= 0.5 deg.
- Attitude steps run at constant hover thrust with the position loops open; the altitude change is reported, not gated.
- Trim hover, 30 s at the exact hover thrust, position loop open: position within 1e-3 m, attitude within 0.05 deg (catches trim, thrust and gravity sign, frame and integration-drift bugs, not feedback stability or tuning).
- Force and torque impulse in position hold (1 N forward, 1 N up and 0.1 N m roll for 0.2 s): back within 0.01 m by 5 s after the impulse and staying within it.
- Hover with +10 % mass: enabled by #33 option A (mass factor 1.1 on the `MassProperties` bus, controllers keep the nominal mass, ADR-0006 D57); position hold from the nominal trim, 20 s: largest deviation <= 0.21 m, within 0.01 m from 10.3 s on (1.3 x the prediction of #99: 0.160 m, 7.85 s).

## M2 Propulsion and power
- Rotor group levels L1 and L2: propeller gz full parity (#59) and BEMT (#60), DC motor and ESC governor (#86), rotor momentum on the body (#87), ESC duty map (#88); battery levels (#61). Design: `docs/PLANT_ARCHITECTURE.md`.
- Each level is an enum member or logical switch in code with a test that L0 output is unchanged (ADR-0005 D31, D34).
Accept: thrust and motor speed limited by command, voltage and rate limits; energy and power computed;
parameters trace to a datasheet or a thrust-stand/flight log (state which).

## M3 Environment and sensors
Wind/turbulence, quadratic body drag (linear rotor drag is propeller L1 in M2), IMU/GNSS/baro/mag with own sample times, noise, bias, delay, dropout.
Accept: each sensor passes its statistics test; sensors read truth, autopilot never does (the first-flight ideal estimator is the one allow-listed exception).

## M4 Basic autopilot
Estimator (attitude, position and velocity) replacing the first-flight stand-in estimator (the controllers and allocator exist since first flight, retuned here), position controller refinements.
Accept: attitude step and hover-in-wind scenarios pass metric thresholds with sensor data only.

## M5 PX4-style structure
Commander/modes (code transition table and a generated state diagram, ADR-0006 D42), navigator, failsafe, parameters, logger.
Accept: log comparison against PX4 SITL on one shared scenario, differences explained.

## M6 Experiment framework
Batch runs (`parsim`), fault injection, Monte Carlo, controller comparison, regression baselines.
Accept: one command reproduces a comparison table from versioned configs.
