# Plant architecture and fidelity levels

Design reference for the plant blocks and their fidelity levels. Decisions: ADR-0005. Acceptance tests and estimates
live in the issue named in each section; this file holds the design (blocks, ladders, equations, parameters, order).
Reference vehicle: PX4 gz x500 only (PX4 v1.18.0, PX4-gazebo-models bb0b9cf9). Repo state when written: main 913a4a3.
Status: stage 1 (skeleton) and stage 2 (Rotor group) approved by the Owner 2026-12-20. Battery, wind and body drag (sections 10
to 12) approved by the Owner 2026-12-23. On `main` (5b37af4), wired into `run_loop` and the model: the propeller levels up to `advanceRatioTable`, Motor L1 and ESC L1 (#86), the battery levels (#61), rotor momentum on the body (#87), ground effect, vortex-ring flag and imbalance as switches (#154, #153), air density (#119), Dryden wind and body drag (#63). Other environment parts, sensors, estimator and rigid-body levels carry names only
until their stage is approved. Change this file only through a PR.

**In brief.**
The plant is a chain of small blocks: mass properties, rotor group (ESC, motor, propeller, hub), wrench sum, rigid body with ground contact, environment.
Each block has a ladder of fidelity levels.
L0 is the simplest model, equal to the PX4 gz model where one exists.
A level is an enum member; a new level fills fields and adds no port, so the controllers never change.
Start with the ladder table in section 4.

| Want to know | Section |
|---|---|
| how the blocks connect and which signals cross | 2, 3 |
| which levels exist for each block | 4 |
| how code and model stay identical | 5 |
| equations and parameters of the rotor group | 7 |
| battery, wind and body drag | 10, 11 |
| what the Owner decided about them | 12 |

## 1. Principles

- Rotor group = one MATLAB Function block per physical step, each over the whole rotor array: `esc`, `motor_electrical`, `motor_mechanical`, `propeller_aero`, `hub_wrench` (ADR-0005 D33, ADR-0006 D76).
- Level switch = enum in a non-tunable parameter, dispatched in code (D31). State at gz `base_link` (D32).
- Fixed ports, superset state, L0-unchanged test per level (D34). L0 = gz hover parity; propeller L1 = gz full parity (D36).
- Battery outside the Rotor, previous-step current (D34).

## 2. Block list and data flow (G0 = 0.25 ms)

```
actuator_outputs (500 Hz, ZOH) ──┐
rotor_environment ───────────────┼──▶ [rotor_group (5 stages) ] ──rotor_wrench──▶ [Wrench sum] ──▶ [Rigid body + contact (rk4Step)] ──▶ x_k+1
power_bus ───────────────────────┘      esc ▸ motor ▸ propeller ▸ hub             ▲   ▲                       ▲
                                                                                  │   │                       │
x_k ──▶ [Body aero] ── aero wrench ───────────────────────────────────────────────┘   │                       │
scenario ── external_wrench ──────────────────────────────────────────────────────────┘                       │
[Mass properties] ── mass_properties ─────────────────────────────────────────────────────────────────────────┘

x_k+1 ──▶ [Unit Delay] ──▶ x_k ──▶ [env, plant.rotorEnvironment] ──▶ rotor_environment
[Rotor x N] ──battery_current_a──▶ [Unit Delay] ──▶ [Battery] ──▶ power_bus
```

All plant-side inputs use the start-of-step state x_k (Unit Delay), in the order of the G0 rows of the schedule table (section 5). No algebraic loop.

| # | Block | Package (MODULES owner row) | Inputs | Outputs | State (superset) |
|---|---|---|---|---|---|
| 1 | Mass properties | `plant` | scenario events (later) | `mass_properties` | none at L0 |
| 2 | Rigid body + ground contact | `plant` | total wrench at origin, `mass_properties` | x (13), x_dot, `*_groundtruth`, `plant_state` | x |
| 3 | Rotor (ESC, motor+shaft, propeller) x N | `propulsion` | `actuator_outputs.output(i)`, `power_bus`, `rotor_environment` | column i of `rotor_wrench`, `rotor_telemetry` | per rotor: omega, motor current, ESC integrator, rotor angle, winding temperature (held constant below Motor L2) |
| 4 | Wrench sum | `plant` | `rotor_wrench`, body aero wrench, `external_wrench` | force_body_n, torque_body_nm at origin | none |
| 5 | Battery | `power` | sum of `battery_current_a` (previous step) | `power_bus`, `BatteryStatus` (10 Hz) | SOC, RC voltage, temperature |
| 6 | Environment | `env` (wind, density); `RotorEnvironment` assembled from x_k by `plant.rotorEnvironment` (#84) | x_k, scenario seed | `rotor_environment` (and air data for aero, sensors) | wind filter states |
| 7 | Body aerodynamics | `env` (or new `aero` row) | air velocity, density, attitude | aero wrench at origin | none |
| 8 | Sensors | `sensors` | truth topics, env, (rotor vibration) | `ImuSample` ... `MagSample` | bias, delay buffers |
| 9 | Estimator | `estimator` | sensor buses (truth at L0) | estimate topics | filter states |
| 10 | Controller + allocator | `ctrl`, `alloc` | estimate topics | `actuator_motors`, `actuator_outputs` | unchanged ports |

## 3. Fixed interface signals

Buses `MassProperties`, `RotorEnvironment`, `PowerBus`, `RotorWrench`, `RotorTelemetry`, `ExternalWrench`: ADR-0005 D35
(fields, sizes, units, L0 values), implemented in `icd/icd_buses.m` by #84.

## 4. Level ladders (names here; equations in sections 7, 10 and 11; other rows carry names only)

| Block | L0 (today, = gz hover) | L1 | L2 | L3 | Existing issue it absorbs |
|---|---|---|---|---|---|
| Rigid body | CG at origin, diag inertia, constant mass | CG offset + full inertia tensor (params) | mass properties as time-varying signal (payload attach/release) | flexible arm modes (vibration path) | #120 (L1, design: section 13) |
| Ground contact | placeholder feet (0.10 m) | x500 skid geometry (0.227 m) | terrain height / slope | | ADR-0003 |
| Propeller | T = kF w^2, Q = km T | + gz rotor drag and rolling moment (gz full parity) | BEMT: C_T, C_Q vs advance ratio and density; or tables C_T(J), C_P(J) | ground effect, vortex ring state, imbalance vibration (on need) | #59 (L1), #60 (L2), #155 (tables) |
| Motor + shaft | gz first-order speed lag tau up 12.5 ms / down 25 ms | DC motor: J_r w_dot = Kt i - Q - Q_f, current limit, voltage headroom | + winding inductance, temperature (on need) | | #86 (L1) |
| ESC | pass-through speed command | closed-loop speed (governor) with active braking | open-loop duty map (BLHeli/AM32 style), efficiency | | #86 (L1), #88 (L2) |
| Rotor dynamics on body | reaction torque only | + J_r w_dot reaction and gyroscopic -w_b x h_r | | | #87 (L1) |
| Battery | ideal, constant voltage | OCV(SOC) + R0 + coulomb count | + 1 RC | + temperature, capacity derate | #61 (design: section 10) |
| Atmosphere | ISA sea level constant | ISA vs altitude + temperature offset | | | #119 |
| Wind | constant (default zero) | constant + Dryden, seeded (D15) | discrete gusts, shear | | #63 (design: section 11) |
| Body aero | none | quadratic drag per axis | centre-of-pressure moment, propwash/blockage | | #63 (design: section 11) |
| Sensors | truth topics | gz SDF noise (IMU, baro, mag, GNSS) | bias walk, delay, dropout | rotor-vibration coupling, clipping | #64 |
| Estimator | truthToEstimate | simple filter | EKF2 subset | | #65, #66 |
| Controller | PX4 v1.18 | research controllers on the same ports | | | unchanged |

Parity notes for M5.2 (#68), from gz-sim8/9 MulticopterMotorModel.cc: gz computes thrust from the joint speed set on the previous physics step (one extra physics-step lag), and the rotor links spin at w/10 (rotorVelocitySlowdownSim 10), so gz gyroscopic effects are 10x too small. Neither is a model we should copy above L0; both explain small log differences.

Rotor inertia: the SDF rotor Iyy 2.61e-5 kg m^2 (mass 16.1 g) equals a uniform rod of 0.14 m, half the 0.279 m diameter; a full-length rod (0.2794 m) gives 1.05e-4. ADR-0005 D37 keeps the gz value (J_r = 3.20e-5 with the motor bell).

## 5. Code pattern (shared by .slx and run_loop)

- Schedule table `src/+models/firstFlightSchedule.m` (#97, ADR-0006 D48): one row per model block with its place and rate group, inputs, outputs, call, state, delays and initial values. `tools/build_first_flight_model.m` builds the model from the rows, and `tools/run_loop.m` runs them: at a shared hit first the delays, then the G1 to G3 rows in table order, then the G0 rows. A new block is a new row, not an edit of these two files. A row other than a delay stands after the rows that make its inputs (`run_loop:order`), and two model rows may not make the same signal (`run_loop:writer`). Rows with `inModel = false` run in `run_loop` only (today `attitude_timeline`) and may replace a value.
- `propulsion.rotorStep(omega_ref_rad_s, s, env, power, pr, p_propulsion, dt)`: scalar, one rotor. `pr` = one element of `p_rotor`; `p_propulsion` = non-tunable struct with the level enums (`level`), the logical feature switches of D38 (not partitioned) and the shared constants `time_constant_up_s`, `time_constant_down_s`, `SIM_GZ_EC_MAX`, `motor_thrust_coeff_n_s2` (k_F) and `rotor_moment_coeff_nm_s2` (k_Q), plus the propeller L1 coefficients of 7.2, computed in `config/vehicle/rotor_params.m`. All of it is non-tunable: changing one in the model means a rebuild.
- Rotor stages, one function and one model block each: `escStep`, `motorElectricalStep`, `motorMechanicalStep`, `propellerStep`, `groundEffectStep`, `vortexRingStep`, `imbalanceStep`, `hubWrench`; 12-slot arrays, unused slots NaN in numeric fields and false in `propeller_model_valid`. ESC and motor L1 read the rotor speed and the propeller torque of the previous step (`rotor_speed_delay`, `rotor_torque_delay` in `rotor_group`), so there is no algebraic loop; L0 ignores both. `hubWrench` at level momentum reads the previous speed too. `propellerStep` returns drag and rolling moment as FRD vectors on the hub, which `hubWrench` adds. Each stage checks the inputs it reads.
- `propulsion.rotorArrayStep(omega_ref_rad_s, s, env, power, p_rotor, p_propulsion, dt)`: runs the stages in that order; trim, linearization and `models.loopSetup` (initial telemetry) call it (trim and linearization always with motor and ESC at L0). The model and run_loop have one row per stage instead. Motor dcMotor and ESC governor go together (`propulsion:params` otherwise); in the model the two motor blocks share the selector `variant_motor`, the ESC has `variant_esc`. `rotorStep` is the independent scalar reference: `tests/propulsionStagesTest.m` compares every bit, so a new level goes into the stage and into `rotorStep`.
- `plant.wrenchSum(rotorWrench, p_rotor, aero, external)`: sum of F_i and r_i x F_i + M_i about the origin. `aero` and `external` both have the `ExternalWrench` type (force and torque at the origin); `aero` is zero at L0.
- `plant.rotorEnvironment(x, wind_ned_m_s, air_density_kg_m3, ground_z_ned_m)`: `RotorEnvironment` from x_k, `height_agl_m = ground_z_ned_m - x(3)` (L0: zero wind, 1.225); `+plant` is an allow-listed truth reader (ADR-0001 D10). L0 `MassProperties` (from `rigid_body_params`, cg 0) and `PowerBus` (from `p`, `config/power/power_params.m`) are constant blocks (`PowerBus` is read by ESC and motor L1); the wind is a constant (`config/env/environment_params.m`) until #63, the density comes from `plant.airDensity` (block `air_density`).
- Level selectors: enumeration classes (D9), e.g. `PropellerModel.gzHover`, `MotorModel.gzLag`. Unused fields of the state struct exist from day one.
- Per-rotor fault and test knobs in `p_rotor(i)`: `thrust_scale`, `torque_scale`, `time_constant_scale`, `omega_max_scale`, all 1 at L0. `thrust_scale` multiplies T_i only and `torque_scale` multiplies Q_i only (the Q seen by both the shaft and the body); `time_constant_scale` multiplies tau_up and tau_down (Motor L0 only; Motor L1 has no time constant); `omega_max_scale` multiplies the 1000 rad/s limit (Motor L0 speed clamp, ESC L1 reference cap; no effect at ESC L2). "Motor 3 at 80 %" thrust = `p_rotor(3).thrust_scale = 0.8` in the scenario.
- `env.airDensity(altitude_amsl_m, p_env)`: density at the level `p_env.level.atmosphere` (`env.AtmosphereModel`), `p_env` = `environment_params`. L1 is the ISO 2533 troposphere with the temperature profile shifted by `temperature_offset_k`, hydrostatic pressure, 101325 Pa at sea level. It takes an altitude, not a truth topic. The loop, the model and `trim_hover` call it through `plant.airDensity(x, p_env)` at `origin_altitude_amsl_m - x(3)`.

## 6. For Each spike and Rotor skeleton

- Spike (#83): For Each + MATLAB Function + partitioned `p_rotor` struct array + codegen, against a test-local scalar
  function. For Each worked but cost about 7x at run time, so the rotor loop stays in code (ADR-0005 D33); since #97 it is
  split into the five stage blocks.
- Rotor skeleton (#85): `rotorStep`, `rotorStepInit`, `rotorArrayStep`, `plant.wrenchSum`, `plant.rotorEnvironment`,
  `config/vehicle/rotor_params.m`, level enums with L0 members; L0 only, no new physics; `run_loop` switches to it.
  `motorStep` and `quadXWrench` stay as the L0 test oracle.
- Impact: #56 drew the Rotor as one block (split by #97), Wrench sum, Unit Delays and L0 constant blocks for mass
  properties, battery and external wrench. #57 applies the impulse through `ExternalWrench`.

## 7. Rotor group (propeller, motor+shaft, ESC, rotor dynamics on body)

Every Rotor-group level up to L2 is defined from gz x500 values plus assumed prop, motor and ESC values (each marked, with its source where one exists). About 24 h of work before the on-need items; L0 stays gz hover parity.

Rules: ADR-0005 D34, D36, D37. Strict rigor + mutation (dynamics). Values marked assumed follow D37.

### 7.1 Notation (per rotor i, FRD)

| Symbol | Meaning |
|---|---|
| omega_i >= 0 | rotor speed, rad/s |
| s_i | spin, +1 CCW seen from above (gz `ccw`), -1 CW |
| a_i | unit thrust axis, L0 [0 0 -1] (up) |
| r_i | hub position from body origin, m (x500: (+-0.174, +-0.174, -0.06)) |
| v_i | hub air velocity = air_velocity_frd_m_s + body_rates x r_i (body minus wind, as gz) |
| V_c = v_i . a_i | axial velocity, > 0 = climb |
| v_perp = v_i - V_c a_i | in-plane velocity |
| Column i of `RotorWrench` | F_i = T_i a_i + H_i ; M_i = -s_i Q_i a_i + M_roll,i + M_gyro,i |

Reference values from gz (PX4-gazebo-models bb0b9cf9, ISA sea level, m = 2.0643 kg):

| Quantity | Value | Derivation |
|---|---|---|
| D, R | 0.2794 m, 0.1397 m | 1345 mesh (13 in) x scale 0.84615 = 11 in |
| A | 0.06131 m^2 | pi R^2 |
| k_F | 8.54858e-6 N s^2 | gz motorConstant |
| k_Q | 1.36777e-7 N m s^2 | k_F x momentConstant 0.016 |
| T_h, omega_h | 5.061 N, 769.4 rad/s (7348 rpm) | m g / 4 ; sqrt(T_h / k_F) |
| Q_h, P_h | 0.0810 N m, 62.3 W per rotor (249 W shaft total) | k_Q omega_h^2 ; Q_h omega_h |
| T/W at 1000 rad/s | 1.69 | 4 k_F 1000^2 / (m g) |
| C_T, C_Q (propeller, n in rev/s) | 0.0452, 0.00259 | k_F (2 pi)^2 / (rho D^4) ; k_Q (2 pi)^2 / (rho D^5) |
| C_T, C_Q (rotor, omega R) | 5.832e-3, 6.680e-4 | k_F / (rho pi R^4) ; k_Q / (rho pi R^5) |
| lambda_h, v_h | 0.0540, 5.80 m/s | sqrt(C_T / 2) ; sqrt(T_h / (2 rho A)) |
| Figure of merit | 0.47 | C_T^1.5 / (sqrt(2) C_Q): plausible for a small prop (0.4-0.65) |

### 7.2 Propeller

**L0 gzHover** (today): T = k_F omega^2, Q = k_Q omega^2, H = 0, M_roll = 0.

**L1 gzFull** (gz full parity, #59). gz-sim MulticopterMotorModel (Martin and Salaun 2010):

```text
H_i      = -lambda_1 omega_i v_perp
M_roll,i = -mu_1 omega_i v_perp            (gz: no s_i, same sign for every rotor)
```

| Param | Value | Source |
|---|---|---|
| rotor_drag_coeff_n_s2_m (lambda_1) | 8.06428e-5 N s^2 / m | gz rotorDragCoefficient |
| rolling_moment_coeff_nm_s2_m (mu_1) | 1e-6 N m s^2 / m | gz rollingMomentCoefficient |

Size: at omega_h, H = 0.062 N per rotor per m/s, 0.248 N/(m/s) for the vehicle (linear drag of the rotors); M_roll = 7.7e-4 N m per rotor per m/s. gz uses the rotor link velocity (= v_i above) and the previous physics step speed (not copied).

Acceptance tests, preconditions and estimate: #59.

**L2 bemt** (#60): uniform-inflow blade element momentum with the pitch taken at 0.75 R (linear twist enters only through theta_75; its forward-flight term -theta_tw mu^2 / 8 is neglected) and Glauert inflow (Leishman, Principles of Helicopter Aerodynamics, ch. 2-3), calibrated so that at V = 0 and rho = 1.225 it returns k_F and k_Q exactly.

```text
U = omega R,  mu = |v_perp| / U,  lambda_c = V_c / U,  lambda = lambda_c + lambda_i
C_T = (sigma a / 2) [ theta_75 / 3 (1 + 1.5 mu^2) - lambda / 2 ]
lambda_i = C_T / (2 sqrt(mu^2 + lambda^2))          (solve for the total inflow lambda: Newton from lambda_h, <= 10 iterations, tol 1e-12)
C_Q = kappa lambda_i C_T + lambda_c C_T + (sigma C_d0 / 8)(1 + 4.65 mu^2)
T = rho A U^2 C_T,  Q = rho A U^2 R C_Q
Calibration (hover): theta_75 = 3 (2 C_T,h / (sigma a) + lambda_h / 2),  C_d0 = 8 (C_Q,h - kappa lambda_h C_T,h) / sigma
M_roll,i = -s_i mu_1 omega_i v_perp                 (sign fix, see below)
H_i as L1
```

| Param | Value | Source |
|---|---|---|
| radius_m | 0.1397 | gz mesh scale (derived) |
| solidity (sigma) | 0.0911 | assumed: 2 blades, chord 20 mm at 0.75 R (Holybro 1045 class, no datasheet) |
| lift_slope_per_rad (a) | 5.7 | assumed: thin airfoil with low-Re reduction (Leishman) |
| induced_power_factor (kappa) | 1.15 | assumed: Leishman typical |
| pitch_75_rad (theta_75) | 0.1484 (8.50 deg) | derived (calibration) |
| profile_drag_coeff (C_d0) | 0.0268 | derived (calibration) |

Result at omega_h (thrust ratio to hover, sigma 0.064 / 0.091 / 0.118): climb 2 m/s 0.889 / 0.861 / 0.838; descent 1.5 m/s 1.072 / 1.092 / 1.107; forward 5 m/s 1.100 / 1.125 / 1.145; forward 10 m/s 1.284 / 1.358 / 1.417. Sigma (+-30 %) shifts the effects by <= 3 points up to forward 5 m/s and <= 8 points at 10 m/s; hover is exact for any sigma.
Rolling-moment sign: advancing blade of a CCW rotor (seen from above) is on the right when v_perp points forward, so it rolls left: M = -s_i mu_1 omega v_perp. gz omits s_i, so its four x500 rolling moments add (4 mu_1 omega_h x 5 m/s = 0.015 N m) instead of cancelling. L2 leaves gz parity here on purpose.
Validity: Glauert inflow invalid in descent -2 v_h < V_c < 0 at low mu (vortex ring), with the local v_h = lambda_h omega R of the rotor (5.80 m/s only at omega_h). Below V_c = -0.5 v_h, L2 limits lambda_c to -0.5 lambda_h (holding lambda) and sets `propeller_model_valid = false`. The bound shrinks with the speed (3.8 mm/s at 1 rad/s), so a slow rotor can clear the flag on the ground; mu > 0.3 does not clear it. PX4 default auto descent 1.5 m/s = 0.26 v_h at omega_h, inside the range.
For omega_i < 1 rad/s the inflow solve is skipped (U -> 0): T = (rho / 1.225) k_F omega^2, Q = (rho / 1.225) k_Q omega^2, `propeller_model_valid = true`. The model is meant for mu <= 0.3; a slow rotor in wind is far outside that (to settle with M3 wind).
In code: `propulsion.propellerStep` at level `bemt`, blade data `p_propulsion.blade` from `propulsion.bemtCalibration` in `config/vehicle/rotor_params.m`. `thrust_scale` and `torque_scale` multiply T and Q after the inflow solution.

**advanceRatioTable** (#155, next to L2): thrust and torque from tables over the advance ratio, propeller convention as in the UIUC and APC data, not the rotor convention of `bemt`:

```text
n = omega / (2 pi),  D = 2 R,  J = V_c / (n D)
T = C_T(J) rho n^2 D^4,  P = C_P(J) rho n^3 D^5,  Q = P / omega
H_i and M_roll,i as L2
```

Linear between the rows. Outside the table the end row holds and `propeller_model_valid = false`; below 1 rad/s J = 0. The in-plane speed does not act on T and Q. The table in `config/vehicle/rotor_params.m` (`p_propulsion.advance_ratio_table`) is computed from the blade data of L2 with `propulsion.bemtCoefficientTable` (J = -0.08 to 0.30, step 0.02), an estimate that repeats L2 in axial flow until measured data replace it (#137). Measured tables start at J = 0: without rows for J < 0 every descent clears the flag.

**L3** (on need, three independent logical switches; they act at every propeller level; ground_effect and vortex_ring read R and rho_0 from the L2 blade data):

| Effect | Model | Params | x500 size | Hours |
|---|---|---|---|---|
| ground_effect | T_IGE = T / (1 - (R / (4 z_h))^2), z_h = height_agl_m - r_i . down_axis_frd, clamp z_h / R >= 0.5 (Cheeseman-Bennett); our addition: the gain fades smoothly to 0 between 4 R and 8 R. Thrust only, torque unchanged (#154) | none new | on the real skids (0.227 m) z_h / R = 2.05: +1.5 % thrust; at rest on the feet of `ground_contact_params` (0.10 m) z_h / R = 1.14: +5.0 % | 2 |
| vortex_ring | flag only (#154): propeller_model_valid false for -2 v_h < V_c < -0.5 v_h, v_h from k_F omega^2 rho / rho_0; no effect below 1 rad/s. An empirical induced velocity (Leishman 2006 curve fit) instead of the L2 hold is left for later | none new | matters only for fast vertical descent (> 0.5 v_h = 2.9 m/s) | 4 |
| imbalance | F = m_p e omega^2 [cos psi, sin psi] in the rotor plane, psi_dot = s_i omega (rotor angle state), e = G / omega_h | prop mass 0.016077 kg (gz), G = 6.3 mm/s (assumed, ISO 21940-11 grade G6.3); per rotor in `p_rotor(i)` with a phase (#153) | 0.078 N at 122 Hz | 2 |

Imbalance is only visible with Sensors L3 (vibration coupling); plant step 0.25 ms samples 122 Hz at 33 points per turn. The 2 ms rate group samples this force without a filter, so the IMU path of #64 needs its anti-aliasing filter at the plant step.

### 7.3 Motor + shaft

**L0 gzLag** (today, as `propulsion.motorStep`): omega_lag = alpha omega_k + (1 - alpha) omega_ref, alpha = exp(-dt / tau), tau = tau_up (0.0125 s) if omega_ref > omega_k else tau_down (0.025 s); then omega_k+1 = omega_lag clamped to [0, SIM_GZ_EC_MAX] (both ends, on the speed, after the lag). The clamped value is the state; T = k_F omega_k+1^2. omega_dot for 7.5 = (omega_k+1 - omega_k) / dt.

**L1 dcMotor** (#86), quasi-static electrics:

```text
i_m = (d V_bus - K_e omega) / R_m          (d and current limits from ESC)
J_r omega_dot = K_t i_m - Q_f - Q(omega, env),  Q_f = K_t i_0 for omega > 0,  omega >= 0
K_e = K_t = 60 / (2 pi K_v)
Coasting ESC (disarmed): i_m = 0 over the whole step, not the i_m formula at d = 0 (that would brake).
Integration: one RK4 step per G0, d and V_bus held (ZOH), Q = c omega^2 with c = Q_k / omega_k^2 held, Q_k from the selected
propeller level at the start-of-step speed (below 50 rad/s c = torque_scale k_Q). Logged currents are at the start-of-step speed.
```

| Param | Value | Source |
|---|---|---|
| motor_kv_rpm_v | 920 | assumed: Holybro X500 V2 motor 2216 KV920 (Holybro product listing) |
| K_e = K_t | 1.0380e-2 V s/rad | derived |
| winding_resistance_ohm (R_m) | 0.10 | assumed: typical 2216 class, no Holybro value found |
| no_load_current_a (i_0) | 0.4 (Q_f = 4.15e-3 N m) | assumed, same |
| rotor_inertia_kg_m2 (J_r) | 3.20e-5 | gz rotor Izz 2.650e-5 + bell 5.47e-6 (assumed 30 g thin shell at 13.5 mm) |

Checks against gz: hover needs i_m 8.20 A, d 0.595, 72.2 W electrical per rotor, 289 W and 19.5 A from 14.8 V (lossless ESC). 1000 rad/s needs 11.74 V (2.93 V/cell), so below that bus voltage the motor can no longer reach gz's maximum speed. Full duty at 14.8 V gives 1230 rad/s without the current limit (it needs 20.3 A; at 20 A about 1220 rad/s) (23 % headroom; ESC caps the reference at 1000). Open-loop small-signal tau at hover J_r / (2 k_Q omega_h + K_t K_e / R_m) = 24.8 ms (gz tau_down 25 ms; not used).
J_r: gz value (ADR-0005 D37); a full-length rod would give 1.046e-4, a real blade lies between.
Not in L1 (Owner 2026-12-23):
- Lowest stable speed, loss of synchronisation and start-up from rest: left out. 150 rad/s (SIM_GZ_EC_MIN) is about 10 % of the no-load speed (1426 rad/s at 14.8 V), near the
  usual limit of back-EMF sensing, but it matters mainly while arming on the ground, where PX4 waits COM_SPOOLUP_TIME (1 s).
- Friction that grows with speed: L2, i_0(omega) = i_00 + i_01 omega + i_02 omega^2 (Drela 2006, eq. 5). The friction is 4.4 % of the electrical hover power; if half of i_0 were proportional
  to omega, hover power would change by about 0.5 %.

Acceptance tests, preconditions and estimate: #86.

**L2** (on need, two switches): winding_inductance: L di/dt = d V_bus - R_m i - K_e omega, L = 30 uH (assumed), tau_e = 0.3 ms = 1.2 G0, so an exact exponential update per step with omega frozen; no effect visible at the 500 Hz control rate, default off. winding_temperature: R_m(T) = R_20 (1 + 0.00393 (T - 20)), C_th T_dot = i^2 R_m - (T - T_amb) / R_th, C_th and R_th assumed (to set from a bench test); matters for endurance and hot hover only.

### 7.4 ESC

**L0 passThrough** (today, as `propulsion.motorStep`): omega_ref = output_i, not clamped; the [0, SIM_GZ_EC_MAX] clamp acts on the speed after the lag (7.3). PX4 output is 150 to 1000 armed and 0 disarmed.

**L1 governor** (closed-loop speed, active braking):

```text
omega_ref = clip(output_i, 0, SIM_GZ_EC_MAX omega_max_scale)
omega_ref = 0 (disarmed): the ESC coasts: d = 0, i_m = 0 (no braking), battery_current_a = 0, int(e) = 0; the governor and limits below are skipped
i_ff = k_Q omega_ref^2 / K_t + i_0,   d_ff = (K_e omega_ref + R_m i_ff) / V_bus
e = omega_ref - omega,   d = sat(d_ff + K_p e + K_i int(e), 0, 1)
integrator frozen while saturated: duty at 0 or 1, or a current limit active (including i_m held at 0 with braking off)
current limit: i_m <= i_max (d reduced to (K_e omega + R_m i_max) / V_bus)
braking on: i_m >= -i_brake (d raised to (K_e omega - R_m i_brake) / V_bus, at most 1);  off: i_m = max(0, (d V_bus - K_e omega) / R_m)
battery_current_a = d i_m   (lossless at L1)
K_p = (J_r / tau_up - 2 k_Q omega_h - K_t K_e / R_m) R_m / (K_t V_nom)   -> small-signal tau at hover = gz tau_up
K_i = K_p / (5 tau_up)
K_p >= 0: for J_r < 1.61e-5 kg m^2 the open loop is already faster than tau_up, the formula turns negative (unstable integrator) and both gains are 0
```

| Param | Value | Source |
|---|---|---|
| governor_kp | 8.26e-4 1/(rad/s) | derived (tau_up 12.5 ms, V_nom 14.8 V) |
| governor_ki | 1.32e-2 1/(rad/s s) | derived (integral time 5 tau_up = 62.5 ms) |
| esc_current_max_a | 20 | assumed: X500-class 20 A ESC, verify against the kit |
| esc_brake_current_max_a | 20 | assumed |
| esc_braking | true | assumed (BLHeli/AM32 damped/complementary PWM) |

Derived values (gains, C_d0, K_e) are computed from unrounded inputs, e.g. J_r = 3.1966e-5.
gz asymmetry: gz has tau_down = 2 tau_up. A governor is symmetric in small signal; up/down differ only at large steps (d = 1 vs braking limit). Accepted: L1 matches gz tau_up, documents the down difference.
Small steps overshoot by about 7 % (PI governor with exact feedforward) and the slow pole (about 0.13 s) leaves 9e-4 rad/s after 1 s and 1e-7 rad/s after 2 s of a 50 rad/s step; the steady error is
therefore judged at 2 s (Owner 2026-12-23). ESC efficiency stays at L2 (#88).
Acceptance tests, preconditions and estimate: #86.

**L2 dutyMap** (BLHeli/AM32 default, no governor):

```text
u = clip((output_i - SIM_GZ_EC_MIN) / (SIM_GZ_EC_MAX - SIM_GZ_EC_MIN), 0, 1),  d = d_idle + (1 - d_idle) u
d = 0 when not armed or output_i < SIM_GZ_EC_MIN       (disarmed: output_i = SIM_GZ_EC_DIS = 0)
the ESC then coasts: i_m = 0, battery_current_a = 0 (no braking)
current limit: i_m <= esc_current_max_a, as L1, by reducing d to (K_e omega + R_m i_max) / V_bus
battery_current_a = d i_m / eta_esc  when d i_m >= 0,   d i_m eta_esc  when d i_m < 0
```

| Param | Value | Source |
|---|---|---|
| esc_duty_idle | 0.110 | derived: steady 150 rad/s (SIM_GZ_EC_MIN) at 14.8 V |
| esc_efficiency | 0.95 | assumed: typical BLHeli ESC |

Thrust vs command becomes nonlinear and voltage dependent, as on a real vehicle. PX4 then needs THR_MDL_FAC and MC_BAT_SCALE_EN set in the vehicle profile; First-flight gates stay on L0/L1.
L2 applies the same current limit parameter as L1, `esc_current_max_a`. A disarmed ESC coasts at L1 and L2, the BLHeli/AM32 default (Owner 2026-12-20).
Open (#88): braking while armed at L2 (whether `esc_braking` and `esc_brake_current_max_a` apply); with no limit, a step from 1000 rad/s to d_idle at 14.8 V gives i_m = -87.5 A.
Acceptance tests, preconditions and estimate: #88.

### 7.5 Rotor dynamics on body

**L0 reactionOnly**: M_i = -s_i Q_i a_i.

**L1 momentum**: rotor angular momentum h_i = s_i J_r omega_i a_i; torque on the body

```text
M_gyro,i = -s_i J_r (omega_dot_i a_i + omega_i (body_rates x a_i))
omega_dot_i = (omega_k+1 - omega_k) / dt   (step average, so the body receives exactly -delta h_i)
```

Size at x500 values: a 100 rad/s step at tau 12.5 ms gives a peak 0.256 N m per rotor, 3.2 x the hover drag torque 0.081 N m: it dominates yaw transients. gz applies it at 1/10 (rotorVelocitySlowdownSim 10): 0.026 N m.
Yaw: the torque per unit of rotor speed change is 2 k_Q omega_h (1 + s / 6.6 rad/s) instead of 2 k_Q omega_h, so the part of J_r is the larger one above 6.6 rad/s. In a reduced yaw model with the
PX4 default gains and gzLag, the overshoot of a 10 deg yaw step falls from 40 % to 20 % and the rise time grows from 0.45 to 0.57 s. Gyroscopic: 0.074 N m per rotor at p = 3 rad/s, but the net is -J_r (body_rates x a) sum(s_i omega_i): 4.8e-3 N m at p = 3 rad/s for sum(s_i omega_i) = 50 rad/s. L1 leaves gz parity on purpose.
In code: `propulsion.hubWrench` (block `hub_wrench`, selector `variant_rotor_body`) takes the speed after the step and its change over the step / dt (`rotor_acceleration_rad_s2` of `motor_mechanical`), the body rates of x_k and J_r = `p_propulsion.motor.rotor_inertia_kg_m2`,
the value the motor L1 uses. The speeds are relative to the body and the body inertia includes the rotors at rest. The moment is held over the step, so the gyroscopic part has a first-order error (1.2e-4 relative after 1 s
at 0.25 ms). `linearize_hover` adds the acceleration torque to the rates.
Acceptance tests, preconditions and estimate: #87.

### 7.6 Order and hours (Rotor group)

| Step | Content | Issue | Hours | Needs |
|---|---|---|---|---|
| 1 | Propeller L1 | #59 | 3 | skeleton |
| 2 | Motor L1 + ESC L1 (Battery L1 separate, #61) | #86 | 9 | step 1 |
| 3 | Rotor dynamics L1 | #87 | 3 | skeleton |
| 4 | Propeller L2 | #60 | 6 | step 1 |
| 5 | ESC L2 | #88 | 3 | step 2, Battery L1 |
| later | Propeller L3 (2 + 4 + 2), Motor L2 (4) | none until needed | 12 | on need |

Total before "later": 24 h.

## 8. Dependency order

1. #55 -> spike #83 -> bus decision #84 -> Rotor skeleton #85 -> #56 -> #57 (First flight done). The spike has no file overlap with #55 and #84.
2. Propeller L1 (#59, gz full parity) - needed before any moving-flight SITL comparison.
3. Motor+shaft L1 + ESC L1 (#86); Battery L1 (#61, battery stage) - voltage only matters once the motor model reads it.
4. Rotor dynamics on body L1 (#87); Propeller L2 (#60, BEMT; density from Atmosphere L1, #119); ESC L2 (#88).
5. Environment: Atmosphere L1 (#119), Wind L1, Body aero L1 (#63); Rigid body L1 (params only).
6. Sensors L1-L2 (#64) -> Estimator L1 (#65) -> M5.2 SITL comparison (#68).
7. Later, on need: Propeller L3, Battery L2-L3, Rigid body L2-L3, Sensors L3, Estimator L2.

## 9. Sources

repo main fde4033 and 913a4a3 (`src/+plant`, `src/+propulsion`, `config/vehicle`, `icd/icd_buses.m`, ADR-0001/0002/0004, ROADMAP); first-flight spec (Owner-approved 2026-12-18; decisions in #19 and ADR-0004); PX4-gazebo-models bb0b9cf9 `models/x500/model.sdf`, `models/x500_base/model.sdf`; gz-sim `src/systems/multicopter_motor_model/MulticopterMotorModel.cc` (gz-sim8 and gz-sim9 branches, identical in the force code); MathWorks For Each Subsystem reference and "Repeat an Algorithm Using a For Each Subsystem" (limitations).

gz-sim `FirstOrderFilter` (same file); Leishman, Principles of Helicopter Aerodynamics, 2nd ed., ch. 2-3 and 5 (BEMT, Glauert inflow, ground effect); Holybro 2216 KV920 product listing (KV, 10x4.5 prop); ISO 21940-11 balance grades; Drela, Second-Order DC Electric Motor Model, MIT, March 2006 (speed-dependent no-load current).

## 10. Battery (#61, design approved by the Owner 2026-12-23)

Own code in `+power`, with the structure of the Simscape Battery Equivalent Circuit so that published parameters fit (Owner, #61).
Model names follow He, Xiong and Fan (2011): Rint, Thevenin. Discharge current is positive, as in PX4 `battery_status` (Simscape: negative).

### 10.1 Levels, `power.BatteryModel`

| Level | Member | Equations |
|---|---|---|
| L0 | `idealSource` (0) | V_bus = `bus_voltage_v` (14.8 V), as today; the state is held |
| L1 | `rint` (1) | V_bus = N_s OCV(SOC) - R_pack I ;  dSOC/dt = -I / (3600 N_p Q_n) |
| L2 | `thevenin` (2) | V_bus = N_s OCV(SOC) - R_pack I - U_1 ;  dU_1/dt = -U_1 / tau_1 + I R_1,pack / tau_1 ;  tau_1 = R_1 C_1 |
| L3 (on need) | logical switch `battery_temperature`, needs L2 | C_th dT/dt = I^2 (N_s / N_p) R_0 + U_1^2 / R_1,pack - (T - T_amb) / R_th ; tables OCV(SOC, T), R_0(T), Q(T) |

R_pack = (N_s / N_p) R_0 + R_w and R_1,pack = (N_s / N_p) R_1, with R_0, R_1 of one cell. I = sum of `RotorTelemetry.battery_current_a` over the
rotors in use, previous step. I is constant over a step, so the update is exact: SOC_k+1 = SOC_k - I dt / (3600 N_p Q_n) and
U_1,k+1 = U_1,k + alpha (R_1,pack I - U_1,k), alpha = -expm1(-dt / tau_1), computed once. The output uses SOC_k and U_1,k. The OCV table is read with SOC limited to
[0, 1]; the state itself is not limited. Not modelled: hysteresis, self-discharge, coulombic efficiency (1), avionics current.

### 10.2 Names and values (`config/power/battery_params.m`, entry `battery_params`)

| Symbol | Parameter | Value | Origin |
|---|---|---|---|
| N_s, N_p | `cells_in_series`, `cells_in_parallel` | 4, 1 | Holybro X500 V2 (4S) |
| V_bus at L0 | `bus_voltage_v` | 14.8 | taken from `power_params`, not typed again |
| Q_n, cell | `cell_capacity_ah` | 5.0 | Holybro X500 V2 hover test pack (5000 mAh) |
| OCV(SOC), cell | `ocv_soc_breakpoints`, `ocv_cell_v` | breakpoints below | Chen and Rincon-Mora 2006, eq. (2) |
| R_0, cell | `ohmic_resistance_cell_ohm` | 3.0e-3 | estimate: 1 to 4 mOhm is typical for larger packs (RC guide) |
| R_w | `wiring_resistance_ohm` | 4.0e-3 | estimate: leads and connector |
| R_1, cell | `polarization_resistance_cell_ohm` | 1.8e-3 | estimate: 0.6 R_0 (ratio 0.63 in Chen 2006, 0.5 in Honcharenko 2026) |
| tau_1 | `polarization_time_constant_s` | 30 | estimate: 33 s in Chen 2006 (short branch), 25 s in Honcharenko 2026 |
| SOC(0) | `initial_state_of_charge` | 1.0 | choice; a scenario overrides it |

Chen 2006: OCV = -1.031 exp(-35 SOC) + 3.685 + 0.2156 SOC - 0.1178 SOC^2 + 0.3201 SOC^3 (polymer Li-ion, 850 mAh). The voltage curve belongs to the
chemistry, so it is used for the larger cell; the resistances are not. Breakpoints 0, 0.01, 0.02, 0.03, 0.05, 0.075, 0.1, 0.15, 0.2, 0.3 to 1.0 in
steps of 0.1, computed from the formula in config; linear interpolation, error at most 16 mV per cell, 5.4 mV above SOC 0.1.
This curve ends at 4.10 V per cell (16.4 V for 4S). A LiPo pack charged to 4.20 V starts at 16.8 V, so a real log begins about 0.4 V higher.
A table and not the formula in the step: a published table can replace it, and `exp` can differ by 1 ulp between compiled and interpreted code.

State: `state_of_charge` (1), `polarization_voltage_v` (V), `temperature_degc` (degC, held at 25 below L3).

### 10.3 Block, buses, rate

- Block `battery` in `vehicle/g0` (0.25 ms) changes from a constant to a row with state and `level = "battery_params.level.battery"` (one Variant Subsystem).
  Calls: `[power_bus, state_of_charge, s] = power.batteryStep(current_a, s, p_battery, dt)`, `power.batteryStepInit(p_battery)`, `power.openCircuitVoltage(soc, p_battery)`.
  `p.battery_params` replaces the constant `p.power` (`p.battery` would repeat the name `level.battery`, which a tunable or inlined struct may not).
- New row `battery_current_sum` in `vehicle/g0` after the rotor group: `propulsion.batteryCurrentSum(battery_current_a, p.rotor)` adds slots 1 to N_rotor only, so the NaN of the
  unused slots never enters and a NaN of a real rotor is not hidden. Output: `battery_current_total_a`.
- New delay `battery_current_delay`: `battery_current_total_a` to `battery_current_total_a_prev`, the one-step delay of ADR-0005 D34. No algebraic loop; no bus changes.
  `PowerBus.bus_voltage_v` stays the only field; `state_of_charge` is a named, logged line.
- Initial condition: `models.loopSetup` iterates bus voltage and hover current to a fixed point and stores the current in `ic.battery_current_total_a` (delay)
  and the battery state in `ic.battery`. U_1(0) = 0 (rested pack).
- `BatteryStatus` (10 Hz): `timestamp`, `voltage_v` = V_bus, `current_a` = I, `remaining` = SOC limited to [0, 1], true values without noise. 10 Hz needs a new rate
  group g4 (100 ms). Nothing reads it yet; see decision 4 in section 12.

### 10.4 What the numbers say (x500, Motor and ESC L1)

- Hover at SOC 1: 17.9 A, 16.12 V (sag 0.29 V). 20 % SOC is reached after 12.6 min at constant hover power. Holybro states about 18 min for its kit;
  the difference is not explained here (mass, propeller efficiency, end of discharge).
- **Limit on R_pack.** Away from the current limit, the delayed current closes a loop with gain g = -R_pack sum(d_i^2 / (eta_esc R_m)), eta_esc = 1 at ESC L1. At d = 1 its size
  is 0.64 (0.67 with ESC L2), so an error changes sign each step and dies out in about 4 ms. From |g| = 1 on, that is R_pack >= 25 mOhm (23.8 with ESC L2), it grows. An aged or
  cold pack, or 8 rotors (|g| = 1.28), crosses that line. ADR-0005 D34 looked only at the size of the delay error, not at this limit. Setup rejects |g| >= 1 at d = 1 when Motor L1 is on; see decision 8.
- With the ESC governor (L1) the sag hardly limits flight: the reachable speed is 1173 rad/s at SOC 0.5 and 1153 rad/s at 0.2, above the 1000 rad/s limit, and falls
  below it only under about SOC 0.02. The effect on thrust becomes visible with ESC L2 (#88).
- Without Motor L1 (#86) every `battery_current_a` is 0, so L1 only shows OCV(SOC(0)).

### 10.5 Tests

| Test | Limit |
|---|---|
| L0 unchanged: 45 s first flight against `main` | bit for bit |
| Constant current: SOC(t) = SOC(0) - I t / (3600 N_p Q_n), N_p = 1 and 2, and V_bus from 10.1 | 1e-12 relative |
| L2 current step: U_1(t) = R_1,pack I (1 - exp(-t / tau_1)); R_1 = 0 gives L1 | 1e-12 relative; bit for bit |
| OCV: breakpoints exact, table rises, SOC outside [0, 1] gives the end values; negative current raises SOC and V_bus | exact |
| Parameters with \|g\| >= 1 at d = 1 are rejected; at 0.64, with d = 1, SOC held at 1 and the speed held at 1400 rad/s (motor current 11.5 A, so the 20 A limit is not active), a voltage error shrinks by 0.64 per step | error id; 1e-9 |
| Energy at L1: integral of (V_bus I + R_pack I^2) dt = 3600 N_p Q_n N_s x the exact integral of the OCV table from SOC(T) to SOC(0) (fails for a wrong sign or capacity) | 1e-6 relative |
| Speed limit at d = 1, L1, SOC held: 1153 rad/s at SOC 0.2 and 948 rad/s at SOC 0.01 (predictions) | 1 % |
| Flight with sag, SOC(0) = 0.3, Motor and ESC L1: the First flight gates, unchanged | FF-xx gates |
| Model against `run_loop` at each level; compiled against interpreted | ADR-0006 D60 classes; 1e-12 |

## 11. Body drag and wind (#63, design approved by the Owner 2026-12-23)

### 11.1 Wind, `env.WindModel`

| Level | Member | Wind velocity in NED (the velocity of the air, not the direction it comes from) |
|---|---|---|
| L0 | `steady` (0) | W = `wind_ned_m_s`, default 0, as today |
| L1 | `dryden` (1) | W + [u_g, v_g, w_g] turned from the wind axes to NED |
| L2 (on need) | later | discrete "1 - cosine" gust, wind shear |

L1 is the Dryden form of MIL-F-8785C, low-altitude model (h below 1000 ft). In metres:

```text
c(h) = 0.177 + (0.000823 / 0.3048) h             (0.000823 per ft; computed, not typed)
L_w = h,  L_u = L_v = h / c^1.2                  (h in m gives L in m)
sigma_w = 0.1 W_20,  sigma_u = sigma_v = sigma_w / c^0.4
Phi_u(w) = sigma_u^2 (2 L_u / (pi V)) / (1 + (L_u w / V)^2)                                      (one-sided, w in rad/s)
Phi_v(w) = sigma_v^2 (L_v / (pi V)) (1 + 3 (L_v w / V)^2) / (1 + (L_v w / V)^2)^2 ;  Phi_w the same with L_w, sigma_w
```

- h: height above ground, limited to [3.048, 304.8] m (10 ft to 1000 ft). The first flight at 2.5 to 3 m sits on the lower limit: L_w = 3.05 m, L_u = 23.05 m, sigma_u / sigma_w = 1.96.
- W_20: wind speed at 20 ft (6.096 m). The mean wind has no height profile here, so W_20 = horizontal magnitude of `wind_ned_m_s`. Zero wind gives exactly zero turbulence.
  A purely vertical mean wind gives none either.
- V: airspeed = |v - W| without turbulence, at least 0.1 m/s. **Frozen-field limit:** the model assumes that the vehicle flies through a frozen gust field. At hover V = |W|:
  the field drifts past the vehicle. This is an approximation: MIL-F-8785C was written for aeroplanes, and rotorcraft literature calls it weak at low speed.
- Wind axes: u_g along the horizontal mean wind, w_g down, v_g completes the right-handed set. The heading is atan2(W_E, W_N), which is 0 without wind (no division), and the turn goes through `+frames`.
  MIL-F-8785C uses the relative wind. Both agree at hover; in crosswind flight ours swaps part of the u and v spectra, but the axes do not jump when the vehicle turns.
- Not modelled: p_g, q_g, r_g (defined with a wing span) and differences between the rotors.

Discrete filters, dt = 2 ms, T = L / V, phi = exp(-dt / T), eta = unit normal numbers; the output before sigma has unit variance:

```text
u:     xi+ = phi xi + sqrt(1 - phi^2) eta,   u_g = sigma_u xi        (every output uses the states before the update)
v, w:  n = eta sqrt(T / dt)
       xi1+ = phi xi1 + (1 - phi) n
       xi2+ = phi xi2 + (dt / T) phi xi1 + (1 - phi - (dt / T) phi) n       (xi1 of the old step)
       v_g = sigma_v (sqrt(3) xi1 + (1 - sqrt(3)) xi2) ;  w_g the same with sigma_w, L_w
```

1 - phi and 1 - phi^2 are computed with `expm1`. Computed (no simulation): variance within 2e-5 and spectrum within 7e-5 of the formula up to w L / V = 3 for V up to 15 m/s. The first-order update of the MathWorks discrete
block uses one pole for all three axes; ours keeps the zero and the double pole of the v and w spectra.

Seed: `cfg.seed` of the scenario. `models.loopSetup` draws the 3 x (ticks + 1) numbers eta once from `RandStream("mt19937ar", "Seed", seed)`; model and `run_loop` read the same table.
It belongs to the tunable `k` (ADR-0006 D52, #98; `k.wind_white_noise`) and has the same size at every level, so a new seed or level needs no recompile. The table covers whole minutes (`models.loopSetup`), so another duration in the same minute keeps its size; a duration in a longer minute changes the size (cases of
one minute count form a Fast Restart group). Size: 0.72 MB up to 60 s, 9.4 MB for 13 min. States start at zero, so the wind at t = 0 is the mean wind and the initial wrench stays right.

### 11.2 Body drag, `aero.BodyAeroModel`

| Level | Member | Force at the body origin, FRD |
|---|---|---|
| L0 | `none` (0) | 0, as today |
| L1 | `quadraticDrag` (1) | F = -(1/2) rho \|v_a\| diag(C_D A) v_a, torque 0 |
| L2 (on need) | later | moment from the centre of pressure, propwash, blockage |

v_a = `RotorEnvironment.air_velocity_frd_m_s` (body minus wind), rho = `air_density_kg_m3`. The factor is |v_a| v_a,i and not |v_a,i| v_a,i: with equal areas the force then
opposes the air velocity in every direction. PX4 EKF2 uses the same form in `fuseDrag`. This is the airframe without rotors; the linear rotor drag is Propeller L1 (7.2), so nothing counts twice.

| Symbol | Parameter (`config/vehicle/body_aero_params.m`) | Value | Origin |
|---|---|---|---|
| C_D A, x and y | `drag_area_m2` (1:2) | 0.020 | comparable airframes: D/q = 0.18 to 0.25 ft^2 (0.017 to 0.023 m^2) at 0 deg pitch, 3DR Solo, Iris+, DJI Phantom 3 without rotors (Russell et al. 2016, Fig. 30, read from the plot) |
| C_D A, z | `drag_area_m2` (3) | 0.040 | estimate: plan area about 0.038 m^2 (plates, arms, skids) times C_D 1.1; +-40 % |

Cross-check: m / (C_D A) = 103 kg/m^2, near the PX4 default `EKF2_BCOEF_X` = 100. Size: 0.31 N at 5 m/s, 1.23 N at 10 m/s, against 1.24 N and 2.48 N of rotor drag;
steady tilt with both 4.4 deg and 10.4 deg.

### 11.3 Blocks, parameters, truth

| Block | Place, rate | Call | Output |
|---|---|---|---|
| `wind_noise` (new) | `scenario/g1`, 2 ms | reads the column of the tick from the table in `k`, by the time of `clock_g1` | `wind_white_noise` (3x1) |
| `wind` (Variant, part `wind`) | `vehicle/g1`, 2 ms, held for g0 | `plant.windStep(x_k, wind_white_noise, s, p_env, ground_z_ned_m, dt)`, which calls `env.drydenStep(height_agl_m, airspeed_m_s, eta, s, p_env, dt)` | `wind_ned_m_s` |
| `body_aero` (Variant, part `body_aero`), replaces the constant `body_aero_l0` | `vehicle/g0`, 0.25 ms | `aero.bodyDrag(rotor_environment, p_body_aero)` | `body_aero` (`ExternalWrench`) |

- `rotor_environment_step` reads the signal `wind_ned_m_s` (as `wind_ned_m_s_g0` after the Rate Transition) instead of `p.wind_ned_m_s`. No bus changes.
- Mean wind: `p.environment.wind_ned_m_s` is the one source; the copy `p.wind_ned_m_s` goes away.
- 2 ms is enough for the wind: the fastest filter pole V / L_w is 5 rad/s at 15 m/s, and the block then costs one eighth of a 4 kHz block.
- `environment_params` gains `level.wind`; `body_aero_params` holds `level.body_aero` and `drag_area_m2`.
- **Truth access (open point of #63 and ADR-0005 D35):** `+env` does not read truth. `plant.windStep` takes height and airspeed from x_k and passes numbers, as `plant.airDensity` does. v and W are both NED there. The allow-list of ADR-0001 D10 stays as it is.

### 11.4 Tests

| Test | Limit |
|---|---|
| L0 unchanged: 45 s first flight against `main` | bit for bit |
| `dryden` with zero wind equals `steady` | bit for bit |
| Filter against the formula: variance and spectrum from the discrete transfer function, V = 1, 5, 15 m/s, w L / V = 0.3, 1, 3 (no random numbers) | 1e-4 relative |
| L and sigma at h = 10, 100, 1000 ft against hand values; limits of h; continuous at both limits | 1e-12 relative |
| Same seed gives the same wind, another seed another wind; no change of the global random stream | bit for bit |
| Wind axes: wind to the north, to the east and at 45 deg; steady wind passes through unchanged | 1e-12 |
| Drag: hand case per axis; equal areas give the same force magnitude in any direction; F . v_a <= 0; zero at zero air velocity | 1e-12 |
| Vertical fall, no rotors: v = v_t tanh(g t / v_t), v_t = 28.7 m/s | 1e-6 relative |
| Hover in steady wind, 5 m/s, Propeller L1: tilt 4.4 deg (prediction above) | 5 % |
| Model against `run_loop`; compiled against interpreted | ADR-0006 D60 classes; 1e-12 |

PSD against the MathWorks Dryden block stays an optional dev comparison (#156).

## 12. Decisions of the Owner (sections 10 and 11)

All eight approved as written, 2026-12-23.

| # | Question | Decision |
|---|---|---|
| 1 | Level names | `BatteryModel` idealSource, rint, thevenin; `WindModel` steady, dryden; `BodyAeroModel` none, quadraticDrag |
| 2 | Home of the body drag: `+env`, `+plant` or a new `+aero` | new `src/+aero` with its own row in MODULES: drag is a property of the vehicle, not of the environment |
| 3 | Values: estimates of 10.2 and 11.2 | accept, calibrate on hardware later (as #137) |
| 4 | `BatteryStatus` at 10 Hz now, with a new rate group g4 | later, with its first reader (battery failsafe or `MC_BAT_SCALE_EN`); until then SOC, voltage and current are logged. This moves a deliverable out of #61 |
| 5 | V in the Dryden filters | airspeed, so hover uses \|W\|; the alternative is a fixed V from the scenario |
| 6 | Turbulence strength | from the mean wind (W_20 = \|W\|); the alternative is its own parameter, which allows turbulence without mean wind (and then needs a heading) |
| 7 | Order | drag and wind first (needs nothing); battery functions at the same time, their wiring after Motor L1 (#86) |
| 8 | Packs with \|g\| >= 1 (10.4) | reject with a clear error now; solve voltage and current together in one step only when an aged pack or more rotors is needed (that changes D34) |

A separate `decision` issue carries the protected edits: level names in ADR-0005 D38, suffixes `_m2`, `_ohm`, `_ah` in ADR-0004 D25, and in `docs/MODULES.md` the
`aero` row and the `env` row (consumes height and airspeed from `+plant`, not the truth topics).
Hours (estimate for a person): battery functions 4, wiring 4; drag 3; wind 6.

Sources for sections 10 and 11:
[Chen and Rincon-Mora 2006](https://rincon-mora.gatech.edu/publicat/jrnls/tec05_batt_mdl.pdf) (IEEE Trans. Energy Conversion 21(2), eq. 2 to 7);
[He, Xiong, Fan 2011](https://www.mdpi.com/1996-1073/4/4/582) (Energies 4(4), Rint and Thevenin; read through a search summary);
[Honcharenko and Yesilevskyi 2026](https://www.etasr.com/index.php/ETASR/article/download/15062/6386/83921) (ETASR 16(2), Table I);
[Battery Equivalent Circuit](https://www.mathworks.com/help/simscape-battery/ref/batteryequivalentcircuit.html);
[Dryden Wind Turbulence Model (Discrete)](https://www.mathworks.com/help/aeroblks/drydenwindturbulencemodeldiscrete.html) (MIL-F-8785C and MIL-HDBK-1797 columns; the MIL document itself was not opened);
[Juhasz 2017](https://gcp-web.sjsu.edu/researchfoundation/docs/AHS_2017_Juhasz.pdf) (limit at hover; search summary);
[Russell et al. 2016](https://rotorcraft.arc.nasa.gov/Publications/files/72-2016-374.pdf);
[X500 V2](https://docs.holybro.com/drone-development-kit/px4-development-kit-x500v2);
[LiPo resistance guide](https://www.rchelicopterfun.com/lipo-internal-resistance.html);
PX4 v1.18.0 `drag_fusion.cpp`, `BatteryStatus.msg`.

## 13. Rigid body L1: offset centre of gravity (#120, design, waits for the Owner)

**Recommendation: do not write this code now.** For the x500 the effect is small, and two of the three parts of "L1" exist already:
the rigid-body code takes any symmetric positive definite 3x3 inertia (checked by `validateRigidBodyParams`, tested in `rigidBodyDerivative` and against the Aerospace oracle;
`cfg.inertia_factor` scales the whole matrix; not yet run in the closed loop), and `MassProperties` carries mass, inertia and `cg_frd_m`. Only the offset itself is missing; `plant.withMassProperties` rejects a non-zero one with an error.

### 13.1 Does it matter for this vehicle?

Estimates by hand and with a reduced pitch model in Python (rigid pitch axis, motor lag, PX4 default gains), not with the MATLAB plant.

| Case | Centre of gravity (CG) offset | Effect |
|---|---|---|
| x500 as in the SDF | 1.9 mm up (rotors) | none in level hover; Ixx changes by 3e-4 relative. Neglected today |
| Battery (0.45 kg) moved 10 mm forward | 2.2 mm | 0.044 N m; front and rear rotors at 774 and 765 rad/s (0.6 % each way); one pitch transient of about 0.6 deg, then the integrator holds it |
| Battery moved 20 mm | 4.4 mm | about 1.25 deg transient |
| Large lateral offset | 10 mm | 0.20 N m; about 2.8 deg transient |
| 0.5 kg payload (point mass, added to c = 0) 0.12 m below the origin | 23 mm down | Ixx + 24 %, hover thrust 74 % of maximum; at 50 rad/s^2 the origin accelerates 1.2 m/s^2 relative to the CG |
| Product of inertia Ixz = 3e-4 kg m^2 | none | principal axes tilt 0.9 deg, coupling 0.7 % of roll into yaw and 1.3 % of yaw into roll; zero by symmetry for the x500 |

What can be used instead today: `cfg.mass_factor`, `cfg.inertia_factor`, and a constant torque in `cfg.external_wrench`. Near hover a lateral offset c acts
as the constant torque c x W in the body frame, with W = [0; 0; m g] (10 mm forward: -0.20 N m about y). That covers the controller question "does the integrator
remove a CG error". Its limits: the real moment is -c x F, so it scales with thrust and is zero in free fall, while the substitute stays constant; a vertical offset gives nothing;
the run starts out of trim (`trim_hover` does not know the wrench); and the origin gets the acceleration of the CG, so a sensor misses the lever arm -c. Wrench events still work, because they add to the constant wrench.

The offset becomes necessary with its first user: a payload, or a real airframe with a measured CG. An IMU away from the origin (#64) does not need it as long as c = 0.
CG dispersions in campaigns (#129) can start with the constant torque for small lateral offsets near hover; if #129 needs more than that, build the offset instead of a larger workaround.

### 13.2 Equations (when it is built)

The state stays at the body origin = gz `base_link` (ADR-0005 D32). c = `cg_frd_m`, I_G = inertia about the CG (as in the bus), F = sum of all forces except gravity,
M_O = sum of all moments about the origin, contact included; all in FRD. omega = body rates, R = body to NED, e3 = NED down;
p_O and v_O are in NED. Mass, c and I_G are constant during a run (a release or a pickup is L2).

    alpha = I_G^-1 (M_O - c x F - omega x (I_G omega))
    dv_O/dt = g e3 + R (F / m - alpha x c - omega x (omega x c))
    dp_O/dt = v_O ;  dq/dt unchanged

Derivation: Newton and Euler about the CG, with M_G = M_O - c x F and a_G = a_O + R (alpha x c + omega x (omega x c)). Gravity acts at the CG, so it gives no moment there.
alpha comes first, so no 6x6 system is solved. Checked in Python: over 1 s with varying force and moment, a full tensor and c = [10; -4; 20] mm, this form and the CG form agree within 2e-14.

### 13.3 What changes and what does not

| Part | Change |
|---|---|
| `rigidBodyDerivative`, `rk4Step`, `withMassProperties` | take c. With c = 0 the present lines run, so L0 stays bit for bit. `MassProperties` is a signal, so generated code keeps both branches (one test per call) |
| `models.loopSetup`, `case_config` | optional `cfg.cg_frd_m` (default zeros) for the true vehicle; the controllers keep the nominal values, as with `mass_factor` |
| `trim_hover`, `linearize_hover` | pass c; level hover still exists, with unequal rotor speeds, while every rotor stays inside its limits |
| Ground contact, stability | a CG above the origin lengthens the friction lever arm. A planar model gives a rate x step of the fastest mode + 4 % at 5 mm, + 8 % at 10 mm and + 17 % at 20 mm up; `ground_contact_params` states 0.47 of a limit of 0.5, so more than about 7 mm up needs softer friction. A CG below the origin helps |
| `groundRestState` | today needs the feet centroid under the CG. See decision 4 |
| `wrenchSum`, hub velocities, contact | no change: forces already act at points measured from the origin. Only comments that say "about the centre of mass" become "about the body origin" |
| Rotor moments | no change: they are free moments |
| Truth topics | no change: position, velocity and acceleration of the origin, as gz. The acceleration must come from dv_O/dt of `rigidBodyDerivative`, never from g e3 + R F / m: the two are equal only while c = 0 (`truthPublisher` already does this). An accelerometer at r adds its lever arm from the origin in the sensor model (#64) |
| ICD | no change: `cg_frd_m` exists |

Values: x500 default c = 0 and the diagonal SDF inertia, so no result changes. Other vehicles set c and I_G in `config/vehicle/`.

### 13.4 Tests (when it is built)

1. c = 0 equals L0 bit for bit, in the function and in the closed loop.
2. Hand case: c = [0.01; 0; 0] m, m = 2 kg, I_G = diag(0.02, 0.03, 0.04) kg m^2, F = [0; 0; -20] N, M_O = 0, q = [1; 0; 0; 0], no rates, g = 0: alpha = [0; -6.6667; 0] rad/s^2 and dv_O/dt = [0; 0; -10.0667] m/s^2.
3. Free fall with spin, a full tensor and all three components of c non-zero: the CG follows a parabola and the angular momentum in NED stays constant.
4. A run in this form equals a run in the CG form written in the test, with non-zero c, rates, F and M_O, a tilted start and a full tensor. The truth acceleration equals the numerical derivative of the truth velocity.
5. Hover trim: the thrust centroid lies under the CG; rotor speeds as in 13.1.
6. Rest on the ground with a lateral offset and with one of 5 mm up (the unfavourable direction): it settles, and rate x step stays below 0.5; code generation; `modelMatchesRunLoop` with an offset.
7. Errors: `cg_frd_m` not finite or of the wrong size, CG outside the feet at a ground start, no hover inside the rotor limits.

### 13.5 Decisions for the Owner

| # | Question | Recommendation |
|---|---|---|
| 1 | Build it now? | No. Keep #120 in the backlog until a payload, a measured airframe or #129 beyond small lateral offsets needs it. The error on a non-zero offset stays, so nobody gets a silently wrong result. The cost of waiting is low: the physics is two lines, most of the 4 h is tests, trim and the ground start |
| 2 | Where is the state when it is built? | At the origin, with the equations of 13.2 (confirms D32). The alternative, state at the CG, needs a conversion in every truth topic and contact point |
| 3 | A level enum and a Variant Subsystem for it? | No. Make "constant mass, any inertia tensor, any c" the one base level, with c = 0 for the x500, and keep the word level for changing mass (L2) and flexible arms (L3). The data already say whether there is an offset, and a level could contradict them. ADR-0005 D31 and ADR-0006 D77 name the rigid body as swappable, so this needs a line in the ADR when built. The alternative is an enum with two members, as in the other blocks |
| 4 | Start on the ground with an offset? | Allow it when the CG lies strictly inside the convex hull of the feet; start level and let the contact settle (about 2.5e-5 rad of tilt for 2.2 mm). The start is then not an exact rest: the first pitch acceleration is about 1.9 rad/s^2 at 2.2 mm. The alternative is a closed-form tilted rest state, valid while all four feet stay loaded (\|c_x\| + \|c_y\| < 0.15 m) |

Estimate for a person when built: 4 h, as in #120.

Sources: own derivation above; the same structure (motion about a body-fixed origin away from the CG) is in Fossen, Handbook of Marine Craft Hydrodynamics and Motion Control, 2nd ed.,
ch. 3 (book not opened, seen through a search summary); masses and positions from the SDF files in section 9; PX4 v1.18 default gains.
