# ADR-0005: Plant architecture and fidelity levels

Status: **Accepted by the Owner** (chat, 2026-12-20: stage 1 "Duyệt cả bốn", stage 2 "Duyệt cả hai"; decision issue #82).
D35 is implemented in `icd/icd_buses.m` by #84; the D33 spike result is recorded by #83.
Scope: how the plant is split into blocks, how each block gains fidelity, and the fixed interfaces between them.
Design reference (equations, parameters, level ladders, order): `docs/PLANT_ARCHITECTURE.md`.
Reference vehicle: PX4 gz x500 only (PX4 v1.18.0, PX4-gazebo-models bb0b9cf9). A real airframe is a new vehicle
profile in `config/vehicle/` (ADR-0001 D14), never an edit of the x500 values.

| # | Decision | Why | Reversal cost |
|---|----------|-----|---------------|
| D31 | **Fidelity level per block = enumeration class in a non-tunable parameter** (`p_propulsion.level`, later one per module), dispatched inside the code. `tools/run_loop.m` and the model run the same code at every level. No Variant Subsystem (ADR-0001 D9 unchanged). | `modelMatchesRunLoop` (#56) must run every level, which a Simulink-only variant cannot; D9 forbids a Variant Subsystem before a second implementation exists. | Medium |
| D32 | **Plant state at the body origin = gz `base_link`.** The centre of mass is an input, `MassProperties.cg_frd_m` (L0 = 0). | gz ground truth is the `base_link` pose; a payload or CG shift then needs no state redefinition. | High |
| D33 | **One scalar Rotor model (ESC, motor+shaft, propeller) run CA_ROTOR_COUNT times**: one MATLAB Function block over `propulsion.rotorArrayStep` (fallback A, chosen by the Owner after the spike #83); the alternative was a For Each Subsystem over `propulsion.rotorStep`. Per-rotor differences and fault knobs live in config `p_rotor(i)` (`thrust_scale`, `torque_scale`, `time_constant_scale`, `omega_max_scale`, all 1 at L0). No clickable per-rotor library blocks (option D rejected). Spike result (#83, MATLAB R2025b, `tests/forEachRotorSpikeTest.m`): criteria 1 to 7 and 9 pass. A For Each Subsystem over the first 4 of 16 slots, with the 1x4 struct array `p_rotor` as a partitioned mask parameter (dim 2, width 1), runs fixed-step at 0.25 ms; each iteration reads its own `p_rotor(i)`, keeps its own `persistent` state, matches a MATLAB loop within 1e-12 over 4000 steps, and code generation (Simulink Coder grt, code only) builds. **With For Each, `p_rotor` must be flagged tunable, on the mask parameter and on the block data**; either one non-tunable is rejected (block data: "cannot reference partitioned mask parameter"; mask parameter: a less direct Stateflow error, output sizes and types cannot be determined). With DefaultParameterBehavior Inlined the generated code holds it as a constant table read by the iteration (`ConstP.<For Each>_p_rotor[ForEach_itr]`), not as a run-time parameter. `p_propulsion` (enum level, logical switch) stays non-tunable and is folded: no field, no use of the enum (only its type definition stays in `_types.h`) and no dead level branch is left in the generated code. The whole `p_propulsion` and `p_rotor(i)` reach the block together, so no switch to `p_shared` is needed: **`rotorStep(omega_ref_rad_s, s, env, power, pr, p_propulsion, dt)`** (#85). Not covered by the spike (for For Each): bus inputs and outputs, `3xN` concatenation, 3-vector fields in `p_rotor(i)`. Runtime in normal mode, 200000 steps, same source, Selector and sink in every model, no signal logging: rotor stage 7.7 us per step as For Each against 0.27 us as one MATLAB Function block (totals 1.72 s against 0.24 s, ratio 7.1; rotor stages alone ratio 28; at 4 kHz that is about 31 ms against 1 ms per simulated second). This is above the 1.5 limit of the issue, so the choice went to the Owner. Choice: fallback A (Owner, 2026-12-21). All rotor fidelity levels live in `rotorStep` code (D31, D33), so For Each adds only diagram structure. It costs about 7.4 us/step in Normal mode (about 1.3 s per 45 s run at 4 kHz, linear in rotor count) and needs untested per-rotor bus packing to 12 slots. Fallback A calls the same `rotorArrayStep` as `run_loop`, so the model matches `run_loop` by design. For #56: the `rotorStep` signature is unchanged; `p_rotor` no longer has to be tunable for per-rotor slicing; `p_propulsion` stays non-tunable; #56 still checks bus I/O and the 16 to 12 slot mapping. | One source for any rotor count; both forms call the same scalar function, so a fallback costs no code. | Low |
| D34 | **Fixed interfaces, superset state.** Each block's step function has fixed inputs, outputs and a state struct sized for its highest planned level; a new level fills fields, never adds ports. Each new level ships one enum member or logical switch (non-tunable) and a test that L0 output is unchanged (<= 1e-12). The rotor state superset is speed, motor current, ESC integrator, rotor angle and winding temperature (held constant below Motor L2). `p_propulsion` (level enums and logical feature switches, non-tunable) is an argument of `rotorStep`. Rotor wrench column i acts at hub i and `plant.wrenchSum` sums it about the origin. Plant-side inputs use the start-of-step state x_k; battery current enters one step late (Unit Delay). | Redrawing the `.slx` and re-testing every gate for each new effect costs more than sizing once. One-step current delay: error <= R0 dI, about 12 mV (0.08 % of 14.8 V). | High once #56 lands |
| D35 | **Interface buses** (non-PX4, ADR-0004 D25 naming, 12 rotor slots, CA_ROTOR_COUNT used; unused slots are NaN in numeric fields and false in `propeller_model_valid`): table below. No PX4 bus changes. Hub position, spin and axis are parameters (`p_rotor(i).position_frd_m`, `.spin_dir`, `.axis_frd`), not signals. | They cross module boundaries (AGENTS rule 4). | High |
| D36 | **Parity.** L0 = the current model = gz parity in hover. Propeller L1 = gz full parity (rotor drag and rolling moment as gz, gz sign). Above L1 a level leaves gz parity on purpose where `docs/PLANT_ARCHITECTURE.md` says so: physical rolling-moment sign at propeller L2; full rotor momentum (gz uses w/10); gz's previous-step thrust lag is not copied. | One level is the SITL comparison target (#68); higher levels are physics. | Medium |
| D37 | **Values.** Rotor inertia J_r = 3.20e-5 kg m^2 (gz rotor Izz plus an assumed motor bell). Motor, ESC and propeller values with no datasheet (winding resistance, no-load current, inductance, thermal, ESC current limits, solidity, lift slope, induced power factor, balance grade) are marked `assumed` with their source in config and replaced by bench data only in a real airframe profile. Derived numbers are computed in `config/vehicle/rotor_params.m`, never typed. | gz is the reference; assumed values change current, saturation voltage and heat, not hover speed. | Low |
| D38 | **Reserved level names.** `PropellerModel` gzHover, gzFull, bemt; `MotorModel` gzLag, dcMotor; `EscModel` passThrough, governor, dutyMap; `RotorBodyModel` reactionOnly, momentum; logical switches in `p_propulsion` (false at L0) ground_effect, vortex_ring, imbalance, winding_inductance, winding_temperature. Each enum class is created with its L0 member (#85); each later member by the issue that implements it. | Names fixed once keep config, tests and logs stable. | Low |

**D35 buses**

| Bus | Field | Size | Unit, frame | L0 value |
|---|---|---|---|---|
| `MassProperties` | mass_kg | 1 | kg | 2.0643 (SDF) |
| | inertia_kg_m2 | 3x3 | kg m^2, FRD about CG | SDF diagonal |
| | cg_frd_m | 3 | m, FRD from body origin | 0 |
| `RotorEnvironment` | air_density_kg_m3 | 1 | kg/m^3 | 1.225 |
| | air_velocity_frd_m_s | 3 | m/s, FRD, body minus wind, at origin | from x_k |
| | body_rates_frd_rad_s | 3 | rad/s, FRD | from x_k |
| | height_agl_m | 1 | m, origin above ground | from x_k |
| | down_axis_frd | 3 | 1, unit vector of NED down in FRD | from x_k |
| `PowerBus` | bus_voltage_v | 1 | V | 14.8 |
| `RotorWrench` | force_frd_n | 3x12 | N, FRD, at hub i | [0 0 -T_i] |
| | moment_frd_nm | 3x12 | N m, FRD (reaction, rolling, gyroscopic) | [0 0 s_i k_m T_i] |
| `RotorTelemetry` | rotor_speed_rad_s, rotor_thrust_n | 12 | rad/s, N | as `plant_state` today |
| | motor_current_a, battery_current_a | 12 | A | 0 |
| | esc_duty | 12 | 1 (0 to 1) | 0 |
| | winding_temperature_degc | 12 | degC (as PX4 `BatteryStatus.temperature`) | 25 |
| | propeller_model_valid | 12 | - (boolean) | true |
| `ExternalWrench` | force_frd_n, torque_frd_nm | 3, 3 | N, N m, FRD at origin | 0 (scenario impulse) |

`RotorTelemetry` is logged at the rotor block output (buses cannot be logged inside a For Each, should it be revisited). `plant_state` gains nothing.
`ExternalWrench` is also the type of the body-aero input of `plant.wrenchSum` (zero at L0). Unit suffixes added to ADR-0004 D25: `_kg_m2`, `_kg_m3`, `_degc` (`icdTest.Units` gains them with #84).

Rejected: Variant Subsystems per level (D31); clickable per-rotor library blocks (D33, option D); For Each Subsystem for the Rotor (D33, Owner 2026-12-21, after #83); state at the CG (D32).
Revisit when: a fidelity level needs native Simulink blocks per rotor (D33 goes back to For Each); a second airframe needs a rotor count above 12 (D5).
