# ADR-0002: PX4 as the reference for architecture and conventions

Status: **Accepted by the Owner** (chat, 2026-12-18; issues #24 and #26).
Scope: where this repo follows PX4 and where it does not. PX4 is a design reference, not a verbatim name
source (license note: ADR-0001 D12). PX4 documentation (`main` branch) was checked on 2026-12-18.

| # | Decision | Why | Reversal cost |
|---|----------|-----|---------------|
| D18 | **Quad X motor order and spin follow PX4**: 1 front-right, 2 rear-left, 3 front-left, 4 rear-right; `actuator_motors.control(i)` is motor i (amended by ADR-0004; was `ActuatorCommand.motor_cmd(i)`). `motor_spin_dir(i) = +1` is a propeller turning counter-clockwise seen from above, whose reaction torque on the body is along FRD +z: motors 1, 2 are +1, motors 3, 4 are -1. Body torque from motor i with thrust `T_i >= 0`: yaw `motor_spin_dir(i) * k_yaw * T_i`; roll and pitch `r_i x [0; 0; -T_i]`. Reference: PX4 User Guide, Airframes Reference, section "Quadrotor x" (motor numbering diagram, an image: re-check against it when a PX4 comparison is first made). Implemented in `plant.quadXWrench` and `config/vehicle/rigid_body_params.m`. | Propulsion, allocator and PX4 log comparison must not each re-derive the signs; an inverted yaw is a classic bug. | High once M2 and the allocator exist |
| D19 | **Architecture follows PX4's multicopter control architecture** (https://docs.px4.io/main/en/flight_stack/controller_diagrams.html): cascade of P and PID controllers, position P -> velocity PID -> attitude P -> body-rate PID -> allocation (mixer), estimates from a separate estimator. Filters sit where PX4 puts them (https://docs.px4.io/main/en/config_mc/filter_tuning.html): gyro notch before the gyro low-pass, ahead of the rate controller, and a separate low-pass on the gyro derivative that feeds the D term (PX4 `IMU_DGYRO_CUTOFF`). Airframe shape is Quad X (D5, D18); world NED, body FRD and the Hamilton quaternion are ADR-0001 D2 and D3. Simulink diagrams follow this conceptual block decomposition; connections between modules go through ICD buses as in `docs/MODULES.md`. | A PX4 user finds every block where they expect it; the PX4 tuning workflow and logs transfer (gains rescale to SI, D20). Exact cut-offs and gains are tunables in `config/`, not decided here. | Medium |
| D20 | **Replaced by ADR-0004 D22 to D30** (verbatim PX4 names and PX4 units on PX4-named items, subset rule, UpperCamel and snake_case with SI suffixes for non-PX4 items). The earlier text (PX4-like names, SI over normalised values) no longer applies. | See ADR-0004. | See ADR-0004 |

## Notes
- Departure from PX4 v1.18 in the allocator (Owner, 2026-12-28, #359): the lateral forces Fx and Fy are not constrained.
  Their rows in the effectiveness matrix are zero, so with tilted motors roll, pitch, yaw and Fz keep their commanded
  values as long as no motor is at a limit. PX4 inverts all six rows, which trades these four axes against Fx and Fy.
  Lateral force may only use a null space that is left; four rotors leave none, so the side force stays as a disturbance.
  At 0 deg tilt the mixer matrix is bit-identical to the one of this repo before the change.
