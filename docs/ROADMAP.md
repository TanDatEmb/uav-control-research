# Roadmap

Rule: a milestone is done only when every acceptance line passes. Numeric targets are **initial**:
calibrate them in the first issue of the milestone, then freeze them.
Out of scope until M2 passes: Variant Subsystems, Model Reference, Monte Carlo, fault injection, App Designer.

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
- Ideal sensors in `src/+sensors/`: output exactly the truth through `ImuSample`, `GnssSample`, `BaroSample`, `MagSample`, with no noise, delay or dropout and no random source. The autopilot still never reads `VehicleTruth` (`check` step 4).
- Stand-in estimator in `src/+estimator/`: consumes only the ideal sensor buses (never `VehicleTruth`) and outputs `VehicleState`, which `ctrl` consumes (`docs/MODULES.md`); simple on purpose (for example noiseless gyro integration with ideal GNSS and barometer). M4 replaces it.
- Static propulsion stand-in: `ActuatorCommand` to thrust and torque through `plant.quadXWrench` (motor order D18). M2 replaces it.
- Cascaded controllers as in PX4 (ADR-0002 D19): rate loop 500 Hz, attitude loop 250 Hz, then velocity and position loops; geometry-based Quad X allocator (`TorqueThrustSetpoint` -> `ActuatorCommand`, motor order D18).
- One runnable top-level `.slx` wiring plant, static propulsion, ideal sensors, stand-in estimator, controllers and allocator. It needs an owner row in `docs/MODULES.md` (AGENTS rule 6) and a `decision` issue; the same issue covers the wider `ctrl` scope (velocity and position loops, sample times as integer multiples of 0.25 ms per D6) and any new setpoint bus in `icd/`.
- Stand-ins keep the ICD bus interfaces, so M2 (propulsion), M3 (real sensors) and M4 (estimator) replace them without controller edits.
Accept (initial targets; calibrate in the first issue of the milestone from measurements and vehicle parameters, then freeze; once frozen, never loosen to pass; approved by the Owner 2026-12-18 after a critique round). Sensor-bus data only, ode4 at 0.25 ms. Rise time is 10-90 %, settling uses a 2 % band. With ideal sensors a hover from trim starts at zero error and can pass even with broken or poorly tuned feedback loops, so the hover scenarios below also include disturbances.
- Trim hover, 30 s: position within 1e-3 m, attitude within 0.05 deg (catches trim, thrust and gravity sign, frame and integration-drift bugs, not feedback stability or tuning).
- Hover with +10 % mass, 15 s: back within 0.01 m by 5 s and stays within it, no sustained ringing (definition fixed in the calibration issue).
- Short force and torque impulse in hover, 10 s: back within 0.01 m by 5 s after the impulse and stays within it (impulse size and duration fixed in the calibration issue).
- Roll and pitch step of 10 deg, each axis: rise <= 0.12 s, settling <= 0.4 s, overshoot <= 10 %, steady-state error <= 0.1 deg, cross-axis peak <= 0.5 deg.
- Yaw step of 10 deg: overshoot <= 10 %, steady-state error <= 0.2 deg, roll and pitch coupling <= 0.5 deg; rise and settling are derived from `yaw_torque_per_thrust_m`, Izz and the maximum thrust, then frozen.
- Position step of 1 m (XY) and 0.5 m (Z): settling <= 4 s (XY) and <= 2.5 s (Z), overshoot <= 15 %.
- Attitude steps run with altitude hold active (XY loops open); the altitude change is reported, not gated.
- All runs: no motor saturation in steady state, fewer than 5 % saturated samples during step and disturbance transients (run durations fixed in the calibration issue; needs a maximum thrust per motor in `config/vehicle/`, added with the static propulsion stand-in).

## M2 Propulsion and power
- Motor dynamics (asymmetric up/down time constants), ESC limits, battery equivalent circuit, voltage sag.
- First Variant only now: static vs dynamic motor (two implementations exist).
Accept: thrust and motor speed limited by command, voltage and rate limits; energy and power computed;
parameters trace to a datasheet or a thrust-stand/flight log (state which).

## M3 Environment and sensors
Wind/turbulence, drag (quadratic + linear rotor drag), IMU/GNSS/baro/mag with own sample times, noise, bias, delay, dropout.
Accept: each sensor passes its statistics test; sensors read truth, autopilot never does.

## M4 Basic autopilot
Estimator (attitude, position and velocity) replacing the first-flight stand-in estimator (the controllers and allocator exist since first flight, retuned here), position controller refinements.
Accept: attitude step and hover-in-wind scenarios pass metric thresholds with sensor data only.

## M5 PX4-style structure
Commander/modes (Stateflow), navigator, failsafe, parameters, logger.
Accept: log comparison against PX4 SITL on one shared scenario, differences explained.

## M6 Experiment framework
Batch runs (`parsim`), fault injection, Monte Carlo, controller comparison, regression baselines.
Accept: one command reproduces a comparison table from versioned configs.
