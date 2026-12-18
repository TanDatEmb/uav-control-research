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

## M2 Propulsion and power
- Motor dynamics (asymmetric up/down time constants), ESC limits, battery equivalent circuit, voltage sag.
- First Variant only now: static vs dynamic motor (two implementations exist).
Accept: thrust and motor speed limited by command, voltage and rate limits; energy and power computed;
parameters trace to a datasheet or a thrust-stand/flight log (state which).

## M3 Environment and sensors
Wind/turbulence, drag (quadratic + linear rotor drag), IMU/GNSS/baro/mag with own sample times, noise, bias, delay, dropout.
Accept: each sensor passes its statistics test; sensors read truth, autopilot never does.

## M4 Basic autopilot
Attitude estimator, rate and attitude controllers, geometry-based allocator, position controller.
Accept: attitude step and hover-in-wind scenarios pass metric thresholds with sensor data only.

## M5 PX4-style structure
Commander/modes (Stateflow), navigator, failsafe, parameters, logger.
Accept: log comparison against PX4 SITL on one shared scenario, differences explained.

## M6 Experiment framework
Batch runs (`parsim`), fault injection, Monte Carlo, controller comparison, regression baselines.
Accept: one command reproduces a comparison table from versioned configs.
