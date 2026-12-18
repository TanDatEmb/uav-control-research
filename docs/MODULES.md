# Modules, owners and contracts

One owner per module and per `.slx`. Owner = a person or one named agent. Changing an owner needs the repo owner's approval.
Interfaces are the ICD buses in `icd/icd_buses.m`; nothing else crosses a module boundary.
Roles (owner / implementer / advisor / review bot): `AGENTS.md`, ADR-0001 D16.

| Module (scope) | Owner | Consumes | Produces | Ts | Contract test (to write) |
|---|---|---|---|---|---|
| `frames` quaternion and rotation utilities (`src/+frames/`) | shared | quaternions, vectors | quaternions, rotation matrices, rotated vectors | none (pure functions) | hand-computed products and rotations, round trips, sign alignment (`tests/framesTest.m`) |
| `plant` rigid body 6-DOF + ground contact | unassigned | forces, torques | `VehicleTruth` | 0.25 ms | free-fall, torque-free rotation, hover equilibrium, rest on ground, step convergence (ADR D6) |
| `propulsion` motor/ESC/prop | unassigned | `ActuatorCommand`, bus voltage | forces, torques, motor speed, current | 0.25 ms | step response, saturation, voltage dependence |
| `power` battery | unassigned | motor current | `BatteryStatus`, bus voltage | 0.25 ms | voltage sag vs current, SOC decrease |
| `env` atmosphere, wind, gravity | unassigned | `VehicleTruth` | wind, density, gravity | 0.25 ms | zero-wind identity, density vs altitude, same seed => same wind |
| `sensors` IMU/GNSS/baro/mag | unassigned | `VehicleTruth`, env | `ImuSample` `GnssSample` `BaroSample` `MagSample` | per bus | noise statistics, delay, dropout, same seed => same noise |
| `estimator` | unassigned | sensor buses | `VehicleState` | 4 ms | static convergence, never reads `VehicleTruth` |
| `ctrl` attitude + rate (+ position later) | unassigned | `VehicleState`, setpoints | `RateSetpoint` (4 ms), `TorqueThrustSetpoint` (2 ms) | 4 ms / 2 ms | step tracking, saturation |
| `alloc` control allocation | unassigned | `TorqueThrustSetpoint` | `ActuatorCommand` | 2 ms | B-matrix from geometry, motor-out case |
| `logger` logging and metrics | unassigned | all buses incl. truth | result files, metrics | any | metric reproducibility |
| `eval` metrics over logged buses (`src/+eval/`) | unassigned | logged buses incl. truth (D10 allow-list) | metrics: rise, overshoot, settle, touchdown, saturation | none (post-processing) | a synthetic second-order step with known rise, overshoot and settle (#57) |
| `models` top-level `.slx` (`models/uav_first_flight.slx`) | TanDatEmb | all buses | logged buses | 0.25 ms base; rate groups 2 ms, 4 ms, 20 ms | compiles, no algebraic loops, matches `tools/run_loop.m` (#56) |

Update this table only through a PR that touches it, with the owner's approval.
