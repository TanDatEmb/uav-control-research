# ADR-0001: Foundation decisions

Status: **Proposed.** Accepted by the owner: **D1, D12, D16, D17** (2026-12-17) and **D2, D3, D4, D5, D6**
(2026-12-18, #9; under D4 motor speed is rad/s; D6 is the revision decided in #9). D7-D11 and D13-D15 pending
owner acceptance (edit this line when done).
Repo: `TanDatEmb/uav-control-research`.
Scope: everything that is expensive to change once two or more modules depend on it.
"Reversal cost" = how much work and how many modules a later change touches.

| # | Decision | Why | Reversal cost |
|---|----------|-----|---------------|
| D1 | **MATLAB R2025b, exact release, for everyone.** Recorded in the `.prj` and README. Upgrade only via ADR. | A model saved in a newer release cannot be opened in an older one; mixed releases = "works on mine". | Medium: re-save every `.slx`, re-run tests |
| D2 | World frame **NED**, body frame **FRD**. | Same as PX4, so SITL logs compare 1:1. Frame sign errors are the costliest bug class (FRD/FLU quaternion bug in a past project). | High: every bus, every test |
| D3 | Quaternion **Hamilton, scalar-first `[w x y z]`**, rotating body -> world. | Same as PX4 (`vehicle_attitude.q`). | High |
| D4 | **SI units** everywhere in code and ICD (m, s, kg, rad, rad/s, N, N·m, Pa, T, V, A); motor speed is in rad/s. Degrees only in plots/UI. | One unit system removes a whole bug class. | High |
| D5 | Actuator command = **normalized [0,1] per motor**, padded to `MAX_MOTORS = 8`, plus `motor_count`. Plant maps command -> motor speed (rad/s). | Quad X first, hex/octo later without an ICD break. Costs 4 unused channels now. | High if postponed |
| D6 | Time: **fixed-step ode4; plant (truth) base step 0.25 ms (4 kHz)**. Sensors and controllers run in rate groups whose periods are integer multiples of the base step (IMU 1 kHz, rate loop 500 Hz, attitude 250 Hz); groups that exchange data through a Rate Transition are also integer multiples of each other. Every module declares its sample time in the ICD; Rate Transitions are explicit. `check` includes a step-convergence test for the plant: the same scenario at h and h/2, state difference under a stated tolerance (initial values over 60 s: position 1e-6 m, quaternion 1e-7, body rate 1e-7 rad/s; calibrate in the first M1 issue). Optional offline reference: variable-step ode45 with tight RelTol, for accuracy studies only. Sensor `time_s` = time of **measurement**; latency is modelled by delivery time, never by editing `time_s`. | The owner wants higher accuracy. Measured in #9: 2.2x the run time of 1 ms for 60 s, and margin for ground contact. The estimator needs measurement time to fuse delayed data. | Medium (time semantics: High if postponed) |
| D7 | Parameters are **data as code** in `config/*.m`. The `.sldd` is **generated** from `config/` + `icd/` by `tools/build_dictionary.m` at project startup and is **not committed**. Tunables are `Simulink.Parameter`. No literal in Constant blocks or inside MATLAB Function bodies. | A committed binary shared by all modules is a conflict hotspot; generated + text sources diff and merge. | Low |
| D8 | **Code-first**: algorithms in `src/` packages (functions / System objects) with unit tests; models only wire them. **One owner per `.slx`.** | `.slx` is binary: no merge, no useful diff, agents cannot review it. | Medium |
| D9 | Variant selectors are **enumerations**, never strings. **No Variant Subsystem until a second implementation exists.** | Variant conditions need numeric/enum values; premature variants add matrix cost with no benefit. | Low |
| D10 | **Truth separation**: `VehicleTruth` is consumed only by logger/metrics. Enforced by a text scan in `check` (code) and Advisor review (`.slx` wiring). | Prevents controllers that only work because they see ground truth. | Low |
| D11 | **No CI.** Gate = `check` run by the owner on the branch before merge (agents without MATLAB write `check: NOT RUN`) + local hooks + GitHub ruleset (PR required, squash only, linear history, no force-push). | Owner decision. A self-reported result is evidence only when someone with MATLAB reproduces it. | Low |
| D12 | License **BSD-3-Clause** (matches PX4). PX4 is design reference only; copying code needs kept notices and an ADR. | Permissive, keeps a path to PX4 comparison/contribution. | Medium |
| D13 | **Public repo hygiene**: no license keys; no employer/third-party proprietary data or parameters; results kept out of git (GitHub Releases or Drive); no Git LFS. | Public clones consume LFS bandwidth quota; proprietary data cannot be un-published. | High (history rewrite) |
| D14 | Names describe **function**, never a vehicle or platform. | Past lesson: platform-specific naming leaked into code and had to be undone. | Low now, high later |
| D15 | **Randomness**: every random source takes its seed from the scenario config; no `rng shuffle`; same seed => bit-identical output (a contract test per stochastic module). | Reproducible noise, Monte Carlo and regression. | Medium |
| D16 | **Roles**: Owner decides/merges; Implementer (Claude) builds; Advisor (agy, a different model) reviews every set of local commits **before push**, read-only; optional review bot (e.g. Codex) is an extra signal, never a gate. No push with an open Blocker. Roles change only via ADR. | An independent second view catches what the author's context hides; read-only advisor avoids parallel branches. | Low |

| D17 | **One shared GitHub account.** Ruleset: PR required, linear history, no force-push, 0 required approvals. An agent merges only after the owner says "merge" in chat for that specific PR. | Owner decision. Soft control: the account cannot tell agent from owner, so the rule and the advisor protocol carry the weight. | Low |

## Open items for the owner
- Accept the remaining decisions (D7-D11, D13-D15), or change them.
