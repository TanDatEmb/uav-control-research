# Modules, owners and contracts

One owner per module and per `.slx`. Owner = a person or one named agent. Changing an owner needs the repo owner's approval.
Interfaces are the ICD buses in `icd/icd_buses.m`; nothing else crosses a module boundary.
Roles (owner / implementer / advisor / review bot): `AGENTS.md`, ADR-0001 D16.

| Module (scope) | Owner | Consumes | Produces | Ts | Contract test (to write) |
|---|---|---|---|---|---|
| `frames` quaternion and rotation utilities (`src/+frames/`) | shared | quaternions, vectors | quaternions, rotation matrices, rotated vectors | none (pure functions) | hand-computed products and rotations, round trips, sign alignment (`tests/framesTest.m`) |
| `util` time conversion (`src/+util/`) | shared | uint64 microseconds, seconds | seconds, uint64 microseconds | none (pure functions) | exact round trip on the 250 us grid, negative difference (`tests/timeHelpersTest.m`) |
| `plant` rigid body 6-DOF + ground contact | unassigned | `RotorWrench`, `ExternalWrench`, `MassProperties` | the truth topics (`vehicle_local_position_groundtruth`, `vehicle_attitude_groundtruth`, `vehicle_angular_velocity_groundtruth`), `plant_state` (`PlantState`), `RotorEnvironment` | 0.25 ms | free-fall, torque-free rotation, hover equilibrium, rest on ground, step convergence (ADR D6) |
| `propulsion` motor/ESC/prop | unassigned | `ActuatorOutputs` (rad/s), `PowerBus`, `RotorEnvironment` | `RotorWrench`, `RotorTelemetry` | 0.25 ms | step response, saturation, voltage dependence |
| `power` battery | unassigned | `RotorTelemetry.battery_current_a` (previous step) | `PowerBus`, `BatteryStatus` | 0.25 ms | voltage sag vs current, SOC decrease |
| `env` atmosphere, wind, gravity | unassigned | `*_groundtruth` topics | wind and density (L0: none) | 0.25 ms | zero-wind identity, density vs altitude, same seed => same wind |
| `sensors` IMU/GNSS/baro/mag | unassigned | `*_groundtruth` topics, env | `ImuSample` `GnssSample` `BaroSample` `MagSample` | per bus | noise statistics, delay, dropout, same seed => same noise |
| `estimator` ideal first-flight estimate (`estimator.truthToEstimate`); real estimator at M4 | unassigned | `*_groundtruth` topics (the one allow-listed reader, D10) at first flight; sensor buses later | `vehicle_local_position`, `vehicle_attitude`, `vehicle_angular_velocity`, `vehicle_acceleration` | 2 ms | estimate equals truth with the filter off, filter gains at the cutoffs, acceleration at rest (`tests/estimatorTruthTest.m`) |
| `ctrl` attitude + rate (+ position later) | unassigned | estimate topics, setpoints | `VehicleRatesSetpoint` (4 ms), `VehicleTorqueSetpoint` and `VehicleThrustSetpoint` (2 ms) | 4 ms / 2 ms | step tracking, saturation |
| `alloc` control allocation | unassigned | `VehicleTorqueSetpoint`, `VehicleThrustSetpoint` | `ActuatorMotors` | 2 ms | B-matrix from geometry, motor-out case |
| `logger` logging and metrics | unassigned | all buses incl. truth topics | result files, metrics | any | metric reproducibility |
| `eval` metrics over logged buses (`src/+eval/`) | unassigned | logged buses incl. truth topics (D10 allow-list) | metrics: rise, overshoot, settle, touchdown, saturation | none (post-processing) | a synthetic second-order step with known rise, overshoot and settle (#57) |
| `models` top-level `.slx` (`models/uav_first_flight.slx`, built by `tools/build_first_flight_model.m`) and the loop setup shared with `tools/run_loop.m` (`src/+models/loopSetup.m`) | TanDatEmb | all buses | logged buses | 0.25 ms base; rate groups 2 ms, 4 ms, 20 ms | compiles, no algebraic loops, matches `tools/run_loop.m` (#56) |

Update this table only through a PR that touches it, with the owner's approval.
