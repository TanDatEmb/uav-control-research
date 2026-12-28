# ADR-0004: PX4 v1.18 naming and units

Status: **Accepted by the Owner** (chat, 2026-12-18, first-flight ICD rev 2; decision issue #49, including the
answers Q1 to Q7 in section "Owner answers" below). PX4 reference: **v1.18.0**, tag e148285b, commit
`935addf1d6bec6e955b155494a52e7eb4b750eb3`; PX4-gazebo-models commit `bb0b9cf974acf4f1bcb5f5fcf80b88841562dea9`.
Amended by ADR-0006 D53 (2026-12-22, #96): the unit-string rule in D25. Answer Q6 amended by the Owner (2026-12-22, #117).
Amended 2026-12-26 (#318, Owner's approval of the v1.2 plan): bus `ActuatorSaturation` and type `int8`, see "Motor saturation" below.
Bus `OffboardControlMode` added (2026-12-26, #319), see "Additions".
Buses `EscStatus` and `EscReport`, nested buses and the types `int16` and `int32` added (2026-12-27, #343), see "ESC telemetry".
Bus `HoverThrustEstimate` added (2026-12-27, #58), see "Hover thrust estimate".
Scope: names, types and units of buses, signals, ports, logs, parameters and functions. Replaces ADR-0002 D20.
Licence note: PX4 names and field lists are facts about an interface; no PX4 code is copied (ADR-0001 D12).

**Context.** ADR-0002 D20 made names PX4-like and units SI. Each new module then needed a name mapping and a scale
factor to reuse PX4 gains and logic, and the mapping was argued case by case.

| # | Decision | Why | Reversal cost |
|---|----------|-----|---------------|
| D22 | **Verbatim PX4 names.** A bus, field or parameter with a PX4 v1.18.0 counterpart of the same meaning, unit and frame uses the PX4 name verbatim: the Simulink bus object takes the PX4 message type name (`VehicleLocalPosition`, from the .msg file name), and signals, ports and logs take the PX4 topic name (`vehicle_local_position`, `vehicle_local_position_groundtruth`). Same case, and the PX4 unit, including normalized thrust, torque and motor values and microsecond timestamps. | A PX4 gain, a PX4 log and a PX4 parameter file then map one to one, with no scale factor. | High once the .slx exists |
| D23 | **Subset, never superset.** A PX4-named bus carries a subset of that message's fields, in PX4 order, with PX4 array sizes. It never carries an extra field. Extra data goes on a non-PX4 bus. | The bus then stays recognisable and a test can compare it with the .msg file (`tests/icdTest.m`, field lists in `tests/+px4test/msgFields.m`). | High |
| D24 | **Types.** PX4 `float32` fields are `double` (a deviation, logged per field). `uint64` timestamps stay `uint64` in microseconds. `bool` is `boolean`. Seconds are derived only through `util.timeUsToS` and `util.timeSToUs`; no raw `uint64` arithmetic elsewhere. | `uint64` subtraction saturates at 0 and mixes badly with `double`; one pair of functions removes the bug class. `double` keeps the plant and the estimator free of single-precision effects. | Medium |
| D25 | **Non-PX4 names.** Items with no PX4 counterpart use UpperCamel for the bus object (`PlantState`) and snake_case for topics, fields and parameters, with a lowercase SI suffix: `_s`, `_kg`, `_m`, `_m_s`, `_m_s2`, `_rad`, `_rad_s`, `_n`, `_nm`, `_pa`, `_v`, `_a`; since 2026-12-23 (#180) also `_m2`, `_ohm` and `_ah` (cell capacity in ampere-hours, as on battery labels). `BusElement.DocUnits` holds the unit string (as in `icd/icd_buses.m`). **Unit strings (amended by ADR-0006 D53):** every ICD unit, on PX4-named buses too, is a string the Simulink unit database knows. A flag, count, bitfield or index has the empty unit `""`; a dimensionless value (normalised thrust or torque, duty, ratio, quaternion or unit-vector component) has `"1"`. `"-"` is not used: Simulink R2025b rejects it ("Encountered error while parsing unit expression '-'"). By type: `boolean`, `int8` (#318), `uint8`, `uint16` and `uint32` elements have the empty unit, `double` and `uint64` (timestamps, `us`) never do; `int16` and `int32` elements (measured values PX4 keeps as integers) have a unit, a nested bus element has none (#343). Names describe function, never vehicle or platform (ADR-0001 D14 for these). | The suffix makes a unit mistake visible at the use site. | Low |
| D26 | **No false reuse.** A PX4 name is never used for a different meaning, unit or frame. A quantity that differs from PX4 gets a non-PX4 name. | A reader who knows PX4 must be able to trust a PX4 name. | Low |
| D27 | **Parameters.** PX4 parameters keep their UPPER_CASE name and PX4 unit (for example deg/s for `MC_ROLLRATE_MAX`); conversion happens once, at the use site. Non-PX4 parameters follow D25. | Parameter files copy across both ways. | Low |
| D28 | **Functions.** Functions and packages are camelCase (`+control/rateControl`) and never share a name with a bus object, ignoring case (Windows file systems are case-insensitive). | A function and a bus object of the same name clash on the MATLAB path and in the dictionary. | Low |
| D29 | **Frames.** NED world, FRD body, Hamilton quaternion `[w x y z]` rotating FRD to NED, as PX4 and ADR-0001 D2, D3. | Unchanged; stated here so the naming rule and the frame rule sit together. | High |
| D30 | **Version pin.** The PX4 reference tag changes only through a decision issue that lists every renamed or re-united item. | A silent bump would change names under the tests. | Medium |

**Amendments to earlier ADRs** (each row's text is changed in place and marked "amended by ADR-0004"):

| ADR item | Was | Becomes |
|----------|-----|---------|
| 0001 D4 | SI everywhere, motor speed rad/s | SI on non-PX4 items (D25); PX4-named items keep PX4 units (D22); motor speed rad/s unchanged on `actuator_outputs` and `plant_state` |
| 0001 D5 | `motor_cmd` [0,1] x 8 + `motor_count`; plant maps command to speed | `actuator_motors.control` [0,1] normalized thrust x 12, NaN unused or disarmed; the output stage applies the THR_MDL_FAC inverse and SIM_GZ_EC_MIN/MAX to give `actuator_outputs.output` in rad/s; the plant motor model takes rad/s; `motor_count` replaced by CA_ROTOR_COUNT |
| 0001 D6 | sensor `time_s` = time of measurement | `timestamp_sample` (uint64 us) = time of measurement; `timestamp` = publish time; periods exact in us (250, 2000, 4000, 20000) |
| 0001 D10 | `VehicleTruth` to logger and metrics only; `check` scans for "VehicleTruth" | truth topics are the three `*_groundtruth` topics and `plant_state` (bus `PlantState`); `check` scans `src/` for `_groundtruth`, `plant_state` and `PlantState`; allow-list `+eval`, `+plant` and the one file `+estimator/truthToEstimate.m` |
| 0001 D14 | names by function, PascalCase buses | applies to non-PX4 items only (D25); PX4 counterparts follow D22 |
| 0002 D18 | `ActuatorCommand.motor_cmd(i)` | `actuator_motors.control(i)`; order 1 FR, 2 RL, 3 FL, 4 RR unchanged |
| 0002 D20 | PX4-like, not verbatim, SI over normalized | replaced by D22 to D30 |

Unchanged: `run_experiment` output `time_s` (a non-PX4 log time vector, already D25 style).

**Owner answers** (first-flight ICD rev 2, questions Q1 to Q7):

- Q1 two parameter profiles, `px4_v1_18_sitl` and `x500_corrected` (done in #48).
- Q2 the hover-thrust estimator is not part of the first flight; until it is ported, hover thrust is `MPC_THR_HOVER`.
- Q3 state source A: an ideal estimator `estimator.truthToEstimate` builds the estimate topics from the `*_groundtruth`
  topics; it is the only allow-listed truth reader besides `+eval` and `+plant` (D10 as amended).
- Q4 `double` (D24). Q5 `uint64` microseconds (D24); the fallback "double in us" was not needed: the codegen spike
  (#47, `tests/modelBuildTest.m`) shows `uint64` bus elements work in a MATLAB Function block and in generated code.
- Q6 *(amended 2026-12-22, #117; was: all five sensor buses, `BatteryStatus` included, keep their names until M3)*
  `ImuSample`, `GnssSample`, `BaroSample` and `MagSample` stay as they are; sensors and estimation come after the
  controllers and the vehicle model are complete. Open in #117: the IMU, baro and mag messages, the GNSS format (when a
  new estimator needs it) and dropout. No dropout or sensor fault is simulated for now. `BatteryStatus` follows D22 to
  D24: `timestamp`, `voltage_v`, `current_a`, `remaining`. Approved rates: IMU 1 kHz, baro and mag 50 Hz, GNSS and
  battery 10 Hz.
- Q7 motor arrays hold 12 slots (PX4 `NUM_CONTROLS`), NaN in unused slots.

**Motor saturation** (#318): the PX4 field `control_allocator_status.actuator_saturation` (`int8`, 16 slots, 2 at the maximum,
-2 at the minimum, 0 neither) travels on the non-PX4 bus `ActuatorSaturation`, with a `timestamp`. `ControlAllocatorStatus`
keeps its four fields: a changed layout is a MAJOR change (ADR-0007 D2), a new bus is not. Unused slots are 0; PX4 gives 2
there, because both limits of an unused slot are 0. Data that PX4 does not have, such as saturation by measured motor
current, goes on this bus and not on a PX4-named one (D23).

**Additions** (2026-12-26, #319): bus `OffboardControlMode` (PX4 `msg/OffboardControlMode.msg`, topic
`offboard_control_mode`, 20 ms) with `timestamp`, `position`, `velocity`, `acceleration` and `attitude`. It says which setpoints
a mission in segments sets. `attitude` true opens position control and hands the attitude setpoint of the mission to the
attitude controller. `body_rate`, `thrust_and_torque` and `direct_actuator` are left out (D23): no mission sets them. The
raw segments follow PX4 v1.18.0 offboard control, where `mc_pos_control` reads `trajectory_setpoint` without smoothing; a
smoothed segment follows `goto_setpoint` (`mc_pos_control/GotoControl`, limited acceleration and jerk) with two
differences: `MPC_YAWRAUTO_MAX` and `MPC_YAWRAUTO_ACC` are converted to radians (v1.18.0 hands degrees to a smoother in
radians), and a new way starts without the durations of the way before.

**ESC telemetry** (2026-12-27, #343): bus `EscStatus` (PX4 `msg/EscStatus.msg`, topic `esc_status`) with `timestamp`, `counter`,
`esc_count`, `esc_connectiontype`, `esc_online_flags`, `esc_armed_flags` and `esc`, 12 nested buses `EscReport` with
`timestamp`, `esc_rpm`, `esc_voltage`, `esc_current`, `esc_temperature`, `motor_temperature` and `failures`. The flight
software may read this bus, never `RotorTelemetry`. Unused slots are 0, as in PX4: an integer has no NaN (the motor arrays of
Q7 keep NaN). `esc_temperature` is NaN, because no ESC heat is modelled and DroneCAN `esc.Status` reports an unknown value as
NaN; `failures` is 0. All ESCs report in one publication (PX4: one per ESC message), so `counter` counts publications.
Period 20 ms and delay 2 ms by default, sources in `config/vehicle/esc_status_params.m`.

**Hover thrust estimate** (2026-12-27, #58): bus `HoverThrustEstimate` (PX4 `msg/HoverThrustEstimate.msg`, topic
`hover_thrust_estimate`, 20 ms) with all nine fields, made by `ctrl.hoverThrustEstimator` after PX4 `mc_hover_thrust_estimator`.
It is always on, as in PX4 (Owner, 2026-12-27; replaces answer Q2). Old data fades through the process noise `HTE_HT_NOISE`,
as in PX4, without a window. `dist_bottom` is constant 0 here, so the 1 m that PX4 asks of it is measured from the height at
which the land detector last said landed. A run can also start in the air. PX4 waits for a new
`control_allocator_status`; that check is left out, because allocation runs in the tick of its thrust setpoint.
Position control and the land detector use `MPC_THR_HOVER` until the first valid estimate and the last valid one from then on, as
in PX4. The low-throttle limit of ground contact is `MPC_THR_MIN` plus a share of the range up to the hover thrust; the share is
0.6 instead of 0.3 until 1 s after the last valid estimate, or to the end of a descent in which it was lost, so a landing is seen
earlier.

**Deviations from PX4 recorded here** (D24 and D26): `float32` fields are `double`; `vehicle_rates_setpoint.thrust_body`
is FRD although the PX4 comment says NED (the PX4 code uses FRD); `vehicle_local_position.z_deriv`, `ax`, `ay`, `az` of
the estimate are the truth derivatives (no estimator dynamics); `vehicle_angular_velocity_groundtruth.xyz_derivative`
is unfiltered while the estimate's is the IMU_DGYRO_CUTOFF low-pass of PX4.

Sources: first-flight spec and ICD rev 2 (Owner-approved 2026-12-18); PX4 v1.18.0 `msg/*.msg`, `msg/versioned/*.msg`,
`src/modules/sensors/vehicle_angular_velocity/VehicleAngularVelocity.cpp`, `src/lib/mathlib/math/filter/LowPassFilter2p.hpp`,
`AlphaFilter.hpp`.
