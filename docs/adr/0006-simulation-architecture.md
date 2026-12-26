# ADR-0006: Simulation architecture and bundle process

Status: **Accepted by the Owner** for the decisions Q1 to Q38 (chat, 2026-12-22 08:19 UTC, "Duyệt all"; decision issue #96).
The wording of the rows is the Implementer's and becomes accepted when the Owner merges this ADR.
The reversal costs are estimates by the thread, not measured.
Amended 2026-12-22 (#151): new rows D75 to D79; D43, D46, D50, D51, D52 and D61 changed in place; the "Now:" note of D57 removed
(done by ee4010b, #99). The decisions are the Owner's (#151 and the go-ahead in chat of 2026-12-22, which waives the separate
"merge"); the wording and the details marked #151 are the Implementer's and open to the Owner's review.
Amended 2026-12-22 (#161): D46 and D77 rules 2 to 7 corrected after the R2025b test of #152, open to the Owner's review.
Amended 2026-12-23 (#193): the run time limit of D48 no longer applies (Owner, chat of 2026-12-23).
Amended 2026-12-23 (#198): new row D80, the frozen model on `release/simulink-v1` (Owner, chat of 2026-12-23).
Amended 2026-12-25 (#239): D61 and D70, when the full check runs (Owner, chat of 2026-12-24).
Amended 2026-12-25 (#312): the branch `release/simulink-v1` is now `release/1.1`; named in D43, D64, D78, D79, D80 and the headings below (Owner, chat of 2026-12-25).
Amended 2026-12-26 (#317): D80 rewritten, the `.slx` is the source on every branch; the texts of D43, D64, D78 and D79 for the release branch now hold everywhere (Owner, chat of 2026-12-25 and 2026-12-26).
Scope: how the Simulink model, its schedule, parameters, logs, runs and views are organised, and how the work is
bundled and checked. Rows describe the target state; "Now" says what the repo does until the named bundle lands.
Measured numbers: Owner's laptop, MATLAB R2025b, 2026-12-22, unless a row says otherwise.
Bundles P1 to P9 are the nine Owner-approved bundle issues (D71). Levels: **R0** = MATLAB only (`tools/run_loop.m`),
**R1** = MATLAB + Simulink.

## Add-on tiers

| # | Decision | Why | Reversal cost: estimate (thread), not measured | Q |
|---|----------|-----|---------------|---|
| D39 | **Two tiers.** Every paper result reproduces at R1. Add-on products appear only as generated developer views, never in `src/`, the model or `check`. The one exception is the codegen tests (`tests/*CodegenTest.m` and the tests that build code): they stay in `check` as gates where MATLAB Coder or Simulink Coder is licensed and are skipped with a reason where it is not (`tools/coder_license.m`); `check` lists every skipped test and passes, and any other incomplete test still fails it. | A reader of the dataset would otherwise need three add-ons (USD 9,970 list). This keeps 100 % of runs at R1 and still uses the Owner's licences for views. | High once results depend on an add-on | Q1 |
| D40 | **Dev jobs, outside `check`:** model coverage of the campaign cases with `cvsim` (Simulink Coverage only) and a Model Advisor MAB report, as `buildtool` dev tasks. | The laptop holds Coverage, Simulink Check, PCT and Embedded Coder; inside `check` they would make the gate unrunnable for readers. | Low | Q3, Q5 |
| D41 | **Licensed toolboxes as test oracles, dev only** (`tools/dev/`): rigid body against the Aerospace 6DoF (Quaternion) block on free-fall and torque-free cases; our linearization against `linearize`. | An independent implementation catches frame and sign bugs that our own tests share. Outside `src/`, the model and `check`, so the no-toolbox rule holds. | Low | Q33 |
| D42 | **Mode logic is a code transition table** (state, guard, action, next), with a generated state diagram and a phase timeline plot: `flight_sequencer` now, commander, navigator and failsafe at M5. No Stateflow. | Every closed-loop run uses the sequencer, so Stateflow would be needed by 100 % of runs, would need a second implementation for `run_loop` (ADR-0005 D31, #56 equivalence) and would reverse ADR-0001 D8. PX4 commander is C++ code, so code keeps the port 1:1. | Medium: rewrite of each state machine | Q2 |

## Model structure and names

| # | Decision | Why | Reversal cost: estimate (thread), not measured | Q |
|---|----------|-----|---------------|---|
| D43 | **Four top-level blocks:** `scenario`, `flight_stack`, `vehicle`, `logging`. Environment and sensors go inside `vehicle` at M3; a fifth bridge block comes with the external bridge task (T28 of the plan). No visualization block in the loop; Dashboard blocks on the canvas are allowed (D79). *(Dashboard added by #151.)* Since D80 there are six: `scenario`, `flight_stack`, `vehicle`, `monitor`, `flight_analysis`, `settings`. `monitor` and `flight_analysis` only observe: no line leaves them, so nothing in the loop can read them. `settings` has no ports: its dialog chooses the flight and the level of each part before a run and writes no file (#201). They replace `logging`, which held terminators only; the logged signals are marked at their producer ports (D78 rule 7) and stay the same. *(Owner, 2026-12-23.)* | Matches the truth boundary (ADR-0001 D10): everything that reads truth sits in `vehicle` or `eval`. Visualization in the loop slows a 4 kHz model. | Medium: rebuild by script, new equivalence run | Q9 |
| D44 | **Block names = PX4 v1.18 module names where one exists** (`mc_rate_control`, `mc_att_control`, `mc_pos_control`, `control_allocator`, `land_detector`); snake_case function names otherwise. | 1:1 mapping to SITL logs (#68) and the PX4 source; topics already follow PX4 (ADR-0004 D22). | Low while the model is generated | Q10 |
| D45 | **`rate_control` splits into `mc_rate_control`, `control_allocator`, `output_stage`**, same order, joined by `vehicle_torque_setpoint`, `vehicle_thrust_setpoint` and `actuator_motors`. **Loose lines** use the existing PX4 ICD bus where one exists and an untyped virtual bus otherwise. | Removes the loose `torque_sp`, `thrust_sp` and `control` lines with no ICD change. The same calls in the same order should stay bit-identical; the golden test checks it. A new ICD bus is justified only if a grouping crosses a module boundary. | Low | Q11, Q13 |
| D46 | **Rate groups are virtual subsystems**, with one area per rate. A Variant Subsystem (D77) may sit inside one; Simulink treats it as nonvirtual at activation time `startup`. It holds blocks of one rate only (our rule, D77 rule 7), and the PR that adds it shows that the L0 output stays bit for bit the same. *(Variant Subsystem added by #151.)* | Virtual keeps sorting, results and generated code. Atomic changes the sorting and forces a new equivalence baseline; useful only with model reference. | Medium: new equivalence baseline | Q12 |
| D47 | **`truth_publisher` runs at G1 (2 ms) inside `vehicle`**, from the same x_k and previous-step wrench as today. | Moves the truth reader out of the flight stack with identical values. Publishing at 4 kHz would cost a derivative evaluation per step and change the timing. | Low | Q25 |

## Readable, tunable model (Owner, 2026-12-22, #151)

Facts about Simulink in these rows come from the MathWorks documentation (sources below the table), except the D77 rules named as tested below the sources.

| # | Decision | Why | Reversal cost: estimate (thread), not measured | Q |
|---|----------|-----|---------------|---|
| D75 | **The core math is ours.** Plant, propulsion, battery, aerodynamics, environment, vibration, sensors and control are our own functions in `src/`, shown as MATLAB Function blocks and subsystems. No blockset or Simscape block in the model, `src/` or `check`. The model uses base Simulink blocks only to wire, delay, change rate, select a variant, log and display. MathWorks tools serve as tooling: Variant Subsystems, project shortcuts, data dictionary, signal display, Dashboard, Simulation Data Inspector, live scripts; Parameter Estimator and frequency response estimation only for fitting and checks in `tools/dev/` (D39 to D41). | Every equation can be read, changed and improved, and results reproduce at R1. | High once a block replaces our math | #151 |
| D76 | **Small blocks.** One MATLAB Function block per physical step or PX4 module, never two steps in one block, grouped into subsystems level by level. Rotor group: `esc`, `motor_electrical`, `motor_mechanical`, `propeller_aero`, `hub_wrench`, each over the whole rotor array (ADR-0005 D33). Each block calls one `src/` function, and `run_loop` calls the same functions in the same order. A step with no physics at the current level still has its block and passes its inputs on (a real L0 choice, not a placeholder). Each block keeps only the state fields it changes: `esc` the integrator, `motor_electrical` current and winding temperature, `motor_mechanical` speed and rotor angle (ADR-0005 D34). Parts of one RK4 step stay in one block: `rigid_body` contains the ground contact force, because it is evaluated at every RK4 stage. | A researcher finds, observes and tunes one effect at a time. The same calls in the same order should stay bit-identical; the golden test checks it. | Medium: more lines and schedule rows | #151 |
| D77 | **A swappable part is a Variant Subsystem** (propeller, motor, ESC, rigid body, environment, controller, and a vehicle profile that differs in structure), rules below. | Alternatives are visible on the canvas and switch between runs. | Medium: rebuild by script, dispatch goes back into code | #151 |
| D78 | **Signal display conventions**, rules below, with the changes listed after them. *(Owner, 2026-12-23.)* | Every signal can be followed and observed without opening code. | Low while the model is generated | #151 |
| D79 | **Dashboard blocks on the canvas**, placed and bound in the file (D80), no lines. Knobs, sliders and switches bind to scalar elements of the tunable `k` (D52) in the model workspace, lamps and gauges to named signals. Each control has limits. Displays only observe, and they use signals of G1 or slower, so they add no 4 kHz load. A moved knob changes `k` in the open model only: a run in which one was moved is exploratory, the run tools always reload `k` through `models.firstFlightSetup`, the changed model is never saved, and a result to keep is rerun from a config. Not used in rapid accelerator mode, which Dashboard blocks do not support. The documentation covers a binding to a struct field and to the model workspace, but not to a field of a `Simulink.Parameter` nor Fast Restart: #98 tests both first and uses one scalar `Simulink.Parameter` per knob if a field does not bind. The Dashboard blocks are on the pages `monitor` and `flight_analysis` and include gauges, number boxes, live charts and buttons. The displays read signals sampled at 40 ms; the lamp `in_contact` reads a G1 signal. The nine sliders keep their names and bindings. Of the five lamps `in_contact` stays and `armed` is new; the other four flags stay in the log, and `torque_setpoint_achieved` is also shown as saturation on the charts page. *(Owner, 2026-12-23.)* | Tuning by hand while watching the response, without losing reproducibility (AGENTS rule 9). | Low | #151 |
| D80 | **The `.slx` is the source, on every branch** (Owner, 2026-12-23 for the release branch, 2026-12-25 for `main`), rules below. `models/uav_first_flight.slx` is edited directly and never rebuilt; `tools/build_first_flight_model.m` is kept as the record of how the file began. | Layout and display are finished by hand, and a rebuild would undo that work. | High: a rebuild loses every edit made in the file | #198, #317 |

**Variant Subsystem rules (D77)**

1. **Selector:** one enum per part, class derived from `Simulink.IntEnumType` (ADR-0005 D38 names), value held in a `Simulink.Parameter` of that enum type, named `variant_<part>`, default L0.
2. **Condition:** one `Simulink.VariantExpression` per choice, `variant_<part>_<member>`, that compares the selector with the integer value of the enum member, for example `variant_propeller_gzFull` = `"variant_propeller == 1"`. The `VariantControl` of the choice is the name of that expression. `tools/variant_selector.m` writes the number from the member into the dictionary, never by hand, and a test compares it with the enum: at `startup` a class name inside a package is an error. At `startup` only `==`, `~=`, `&&`, `||` and `~` are allowed. No string selector, no label mode, no `(default)` choice, `AllowZeroVariantControls` = `off`, so a missing choice is an error.
3. **Place:** selectors and expressions are in the generated dictionary, because a `Simulink.VariantExpression` cannot be in the model workspace. A selector is a choice, not a parameter value (D51). Storage class `Auto`, tested on scratch models with `DefaultParameterBehavior` = `Inlined` (#152). Run tools and tests set a selector through `Simulink.SimulationInput`, never by saving the dictionary. A shortcut changes it in the open session only; project startup regenerates the dictionary with the L0 defaults.
4. **Activation time:** `VariantActivationTime` = `startup`. Simulink then checks and compiles every choice, and the active one can change between runs without a recompile, also under Fast Restart. A choice whose output has another size or type is a compile error. Port names and rates are ours to check (rules 6 and 7). Every choice subsystem has `TreatAsAtomicUnit` = `on`; a virtual one is a compile error. An output of a Variant Subsystem may not reach one of its own inputs in the same step, directly or through other blocks, even when the paths inside are independent (compile error or algebraic loop error). A feedback path from an output to an own input either already has a Unit Delay in the model, or the independent paths go into separate Variant Subsystems on the same selector; no delay is added for this, because it would change the result.
5. **One source for the level:** the run tools set the selector and the level enum in `p` from the same config value; `run_loop` dispatches that enum in code (ADR-0005 D31). Where one part has several blocks, one Variant Subsystem wraps them (`motor` holds `motor_electrical` and `motor_mechanical`), unless rule 4 needs separate ones. A choice calls the `src/` functions of its level directly and never reads the level from `p`, which is inlined and stays old under Fast Restart (D52). A test compares selector and level.
6. **Ports:** Inport and Outport blocks at the Variant Subsystem boundary (bus element ports are supported there only from R2026b). All choices have the port names of the boundary in the same port order; Simulink does not report a difference, so a test on the built model checks it.
7. **One rate each:** a part that spans rates (controller, vehicle profile) gets one Variant Subsystem per rate group on the same selector: for the controller around `mc_pos_control`, `mc_att_control` and `mc_rate_control`. A controller that needs other rate boundaries needs its own decision (#130). Simulink accepts two rates inside one choice, so a test on the built model checks that each choice has one compiled discrete rate, the one of its rate group. A vehicle profile that differs only in values, as all present ones do, stays a config file, not a variant.
8. **When:** a slot may exist with one choice; a further choice comes with its implementation and tests. No empty or placeholder choice, so the slot for INDI (#130) is added with INDI.

**Signal display conventions (D78)**

1. **Named:** every line that crosses a subsystem boundary, enters a Rate Transition or is logged. The name is set once, at the output port of the block that produces the signal. PX4 topic name where one exists (ADR-0004 D22), otherwise the ICD bus or signal name in snake_case with its unit suffix (ADR-0004 D25). A delayed or rate-changed copy adds a suffix: `_prev` after a Unit Delay, `_g0` to `_g3` (receiving group) after a Rate Transition.
2. **Labels shown:** a named line shows its name at the producer. Downstream of a subsystem or bus element port the name is not typed again: `ShowPropagatedSignals` = `on` on that output port shows it as `<name>`. Where several bus elements form a new virtual bus there is nothing to propagate, so that line is named where the bus is formed. Lines inside a small block group that neither cross a boundary nor are logged need no label.
3. **Buses:** In Bus Element and Out Bus Element ports at every subsystem boundary, except Variant Subsystems (D77 rule 6). One port per topic; a line that is not a bus uses Inport and Outport. ICD bus type where one exists, untyped virtual bus otherwise (D45).
4. **Coloured:** `SampleTimeColors` = `on`; colour means rate and nothing else, so no block or line gets a colour by hand. Inside each top-level subsystem every rate group sits in one area titled with group and period (`G0 0.25 ms`, `G1 2 ms`, `G2 4 ms`, `G3 20 ms`), all areas in the same light grey.
5. **Overlays:** `ShowPortDataTypes` = `on` with `PortDataTypeDisplayFormat` = `AliasTypeOnly` (shows the bus name), `ShowPortUnits` = `on`. `ShowLineDimensions`, `SampleTimeAnnotations`, `ShowStorageClass`, `ShowDesignRanges` and `ShowAllPropagatedSignalLabels` stay `off`.
6. **Units and descriptions:** a bus line takes them from its bus elements in `icd/`, because Simulink ignores the `Unit` of a `Simulink.Signal` whose type is a bus. Every other named line has a `Simulink.Signal` of the same name in the dictionary with `Unit` (D53 strings) and `Description`; its producer port has `MustResolveToSignalObject` = `on`. One object belongs to one line: for a swappable part the producer port is the output of the Variant Subsystem, not the ports inside the choices, and the `_prev` and `_g0` to `_g3` copies have no object. The model must still compile without a unit warning (D53). A vector with mixed units (`x_k`) has the unit `""` and lists the units in `Description`.
7. **Logged:** at the producer's output port, once per signal, logged name = line name. Which signals are logged comes from the logging set (D54), never from a hand-set flag. Exceptions: the logged names `state`, `torque_sp`, `thrust_sp` and `control` are internal names that differ from the topic names; they change with the ULog names of M5 (#139).
8. **Checked:** a test on the built model fails on an unnamed line of rule 1, a wrong setting of rules 4 and 5, a block colour set by hand, a missing signal object of rule 6, or a logged name that differs from its line name.

**Changes to D78 (Owner, 2026-12-23 and 2026-12-25)**
- Rule 1: a delayed or rate-changed copy adds **no suffix** (Owner, 2026-12-25, #278). The name is the name of the signal; a Unit Delay, Delay or Rate Transition block on the line shows the change, and ADR-0008 I3 finds a previous-step input by following the port back to the delay. `_prev` and `_g0` to `_g3` do not appear in a line, port, tag, Goto, From, Rate Transition or clock block name (ADR-0008 I10). Log names, bus names, MATLAB Function arguments and state fields keep their names (ADR-0007). Rule 6: a copy line has no signal object of its own.
- Rule 2: a name that the port of a block already shows is not repeated on the line (`ShowPropagatedSignals` = `off` there).
- Rule 3: between two top-level blocks there is one virtual bus with the topics as elements, not one line per topic.
- Rule 4 becomes: colour means the role of a block (flight software blue, physics orange, experiment green, display grey, helpers white); `SampleTimeColors` = `off`. The rate groups have names that say what they do, and the heading of the page gives the period: `flight_stack/g3` = `position_loop`, `flight_stack/g2` = `attitude_loop`, `flight_stack/g1` = `rate_loop`, `vehicle/g1` = `wind_and_truth`, `vehicle/g0` = `physics`, `scenario/g1` = `clock_and_wind_noise`, `scenario/g0` = `push_events`. The schedule table keeps g0 to g3.
- Rule 5 becomes: port data types and port units are hidden on the canvas (`ShowPortDataTypes`, `ShowPortUnits` = `off`); units stay in the bus elements and signal objects (rule 6).
- Rule 9 (new): no text, picture or scale on the canvas holds a typed parameter value. A text holds `{name}`; `tools/canvas_values.m` fills it from the model workspace at the start of each run, together with the scales of dials and charts. A name, its value and its unit are three separate items. A test fails on a typed value with a unit.

**Rules of the `.slx` as source (D80)**

1. **Source:** `models/uav_first_flight.slx` is edited in the Simulink window or by MATLAB commands on the file and is never rebuilt. Where D43, D44, D48, D67 and D77 to D79 speak of a generated or built model or say that the build script creates, sets or places something, the editor of the file does it; what these rows ask of the model itself still holds, and a reversal cost there that counts on a rebuild by script is now the cost of the same change in the file. D78 rules 4, 7 and 8: block colours set by hand are only the role colours of the Simulink v1 layout; rule 7 (logged name = line name) stays a requirement on the file, and its test in rule 8 runs only where it works without the build script; the other tests of rule 8 that need the build script are replaced by the tests of rule 2.
2. **Checks:** no build task, project shortcut or test rebuilds the file or compares it with a build. `tests/modelScheduleTest.m` compares every row of `models.firstFlightSchedule` with its block: place, rate, code, types, start values and wiring (#199). `tests/modelDisplayTest.m` and `tests/modelCanvasTest.m` test names, display settings, colours and signal objects on the file, `tests/layoutRatchetTest.m` the layout (ADR-0008). A new block is one row and one block in the file, in the same PR; with only one of the two the test fails.
3. **Behaviour:** a change of layout or display leaves the L0 first flight bit for bit the same, and the model still matches `run_loop` within `tests/modelEquivalenceTest.m`.
4. **The script is a record** of the model at v1.1. It is not updated for new modules, no test needs it, and it builds only into a folder it is given other than `models/`, and never replaces a model file (#317).
5. **Between branches:** the model is developed on `main`. A `release/X.Y` branch gets fixes only, and `main` is not merged into it. A fix made there comes to `main` in a PR of its own that cherry-picks it: `main` takes squash merges only, so it does not have the commits of the release branch. An `.slx` is never merged by git. In either direction it is taken as a whole file only when, after a `git fetch`, `git rev-parse` gives the same blob for the file before the fix (`<fix>~1:models/uav_first_flight.slx`) and for the file on `origin/<target>`; otherwise the change is made again in the file of the target. The one-PR rule of AGENTS.md rule 6 holds for these PRs too. When `release/X.Y` is cut, the default base of `tests/layoutRatchetTest.m` is set to that branch there.

Sources (read 2026-12-22; the pages describe R2026b, the later additions they list are named above):
[activation times](https://www.mathworks.com/help/simulink/var/activate-variant-during-different-stages-of-simulation-and-code-generation-workflow.html),
[variant control variables](https://www.mathworks.com/help/simulink/var/use-variant-control-variables-in-variant-blocks.html),
[VariantExpression](https://www.mathworks.com/help/simulink/slref/simulink.variantexpression.html),
[Variant Subsystem](https://www.mathworks.com/help/simulink/slref/variantsubsystem.html),
[appearance parameters](https://www.mathworks.com/help/simulink/slref/model-appearance-parameters.html),
[label propagation](https://www.mathworks.com/help/simulink/ug/signal-label-propagation.html),
[Simulink.Signal](https://www.mathworks.com/help/simulink/slref/simulink.signal.html),
[ParamSourceInfo](https://www.mathworks.com/help/simulink/slref/simulink.hmi.paramsourceinfo.html).
Rules 1 to 4, 6 and 7 of D77 were tested in R2025b on scratch models, with an enum class inside a package for the selector
([results](https://github.com/TanDatEmb/uav-control-research/issues/152#issuecomment-7958863860)). #152 tests rule 5 when it converts the first part.

## Schedule table

| # | Decision | Why | Reversal cost: estimate (thread), not measured | Q |
|---|----------|-----|---------------|---|
| D48 | **One schedule table, `src/+models/firstFlightSchedule.m`**, returns a struct array; the build script generates the model from it and `run_loop` executes it. Accepted if the executor takes at most 1.2x the wall time of the hand-written loop (57 to 63 s per 45 s flight); otherwise the approved fallback is to generate the `run_loop` text from the table. **Spike first (3 h):** three rows built into virtual subsystems with the Rate Transition at the receiving inport, bit-identity against `run_loop`, and the executor speed. Above 1.2x the P3 thread stops and asks the Owner before it uses the fallback. *(#193: the table passed at 1.19x (#97, PR #174). The limit has served its purpose and no longer applies: `run_loop` is the reference and campaigns run on the model (D49), and the old loop lacks later physics steps such as #119, so the ratio no longer compares like with like.)* | Typed, diffable, needs no parser, and keeps function handles and types. #47 and #56 ran 2 to 3x over on codegen and bit-identity surprises; the spike moves those before 54 h of strict work. | Medium: both executors read it | Q8, Q30 |
| D49 | **`run_loop` stays as reference**, golden test and R0 reproduction path; campaigns run on the model. | It is 12x slower than the loaded model, but it is the only closed-loop path without a Simulink licence and the equivalence anchor (#56). | Medium: loses the anchor | Q27 |
| D50 | **Order:** the model restructuring starts right after #57, before the battery (#61) and the environment and sensor blocks (#63, #64). | Each block added earlier is wired by hand and then wired again. The M2 rotor levels (#59, #60, #86, #87, #88) live in `rotorStep` code and are not blocked; #97 moves the code present by then into the step functions of D76, and a level that lands later goes into those. | Low | Q21 |

## Parameters, units and Fast Restart

| # | Decision | Why | Reversal cost: estimate (thread), not measured | Q |
|---|----------|-----|---------------|---|
| D51 | **Single parameter source.** The model reads its parameters from its model workspace, filled only by `models.firstFlightSetup`. The dictionary holds buses, enums, the ConfigSet, the `Simulink.Signal` objects of D78 and the variant selectors of D77, no parameter values. Inside `p` each value exists once (no `p.gains` beside `p.pos` and `p.att`). Now: `tools/build_dictionary.m` still adds the `config/` entries to the dictionary; the gains live in the tunable `k.gains` (#182) and `p` holds the structural values. | Probe: `ROLLRATE_P` and `MC_ROLL_P` set in `p.gains` changed nothing, because the model reads other copies. One function serves `run_loop` and the model, with no dictionary rebuild per config edit. Project shortcuts (#102) choose a set (selectors and a scenario); the values stay in `config/` and pass through `models.firstFlightSetup`. *(Signals, selectors and shortcuts added by #151.)* | Medium | Q6 |
| D52 | **`p` structural and inlined, `k` tunable** (gains, setpoints, impulse sizes, initial state) as `Simulink.Parameter`. Fast Restart only inside a group of cases with equal structure. Gate: an applied-change test, bit for bit. Until it lands, runs do not use Fast Restart. A variant selector (D77) may also change under Fast Restart; every other change of `p`, including the feature switches, still needs equal structure or a recompile. *(Selector added by #151.)* | Fast Restart takes 2.0 to 2.6 s against 4.9 to 5.1 s per 45 s flight, but today it ignores every change of `p` and `ic`. Saves about 22 s on 9 cases and 4.5 min on 100. Making everything tunable would un-fold the level enums that ADR-0005 D33 relies on; from #152 on the variant choice replaces that folding in the model, and inactive choices are compiled but not run. | Medium | Q7 |
| D53 | **ICD units are strings Simulink knows:** `""` for a flag, count, bitfield or index, `"1"` for a dimensionless value, never `"-"` (rule text: ADR-0004 D25). `icdTest` compiles a model with every distinct ICD unit and fails on any warning. Generated models set `UnitsInconsistencyMsg` to `warning`. Now: `tools/build_first_flight_model.m` still sets `none`; the next bundle that rebuilds the model (P3) changes it. | `"-"` was the only rejected string of 20, on 28 of 122 elements (all flags, counts, bitfields or indices, so all became `""`). R2025b has no `error` value for this diagnostic, so the test enforces it. | Low | Q14 |

## Logging

| # | Decision | Why | Reversal cost: estimate (thread), not measured | Q |
|---|----------|-----|---------------|---|
| D54 | **Three logging sets:** `minimal` (no G0 rotor buses), `control` (G0 decimated by 10), `full` (to file). A single run uses `control`, a campaign `minimal`. | 293 MB per 45 s run, 72 % of it from `rotor_telemetry` and `rotor_wrench`; `minimal` drops about 210 MB per run. | Low | Q15 |
| D55 | **Run outputs** go to the git-ignored `results/`; dataset files are GitHub Release assets (ADR-0001 D13). | Keeps the repo clean (AGENTS rule 11) and gives readers a versioned download per tag. | Low | Q16 |

## Runs and campaigns

| # | Decision | Why | Reversal cost: estimate (thread), not measured | Q |
|---|----------|-----|---------------|---|
| D56 | **Scenario files `config/scenario/*.m`** return a case array with an event timeline (steps, impulses, mass scale) and a seed. QGC `.plan` import at M5. | First-flight acceptance needs at least 9 cases; one runner removes the per-test setup code. | Medium: every scenario file | Q24 |
| D57 | **Model mismatch (#33, option A, limited):** a scenario states a mass factor and an inertia factor, default 1, applied to the `MassProperties` bus only. Controllers, allocator and estimator keep the nominal values. Thrust and yaw factors are the per-rotor `thrust_scale` and `torque_scale` of ADR-0005 D33 set equal on all rotors (they replace `thrust_gain` and `yaw_torque_ratio` of the #33 text). No random source: M6 draws the factors from the scenario seed (ADR-0001 D15). | Enables the "+10 % mass" hover of the ROADMAP with two factors and one control point. | Low | #33 |
| D58 | **Trim and linearization now:** `fzero` or Newton trim and central-difference A, B on the `src/` functions. | Feeds the response predictions behind the first-flight gates (D-3, #19) without Simulink Control Design. | Low | Q23 |

## Verification and tolerance classes

| # | Decision | Why | Reversal cost: estimate (thread), not measured | Q |
|---|----------|-----|---------------|---|
| D59 | **The gate stays `runtests` through `check`.** No Simulink Test. | Test Manager rejects plain `matlab.unittest`, so it would add a second test style that readers cannot run. | Low | Q3 |
| D60 | **Tolerance classes are fixed up front** (table below). A thread may apply an existing class with a written cause in the PR, and the Owner reviews it there. A new class or a looser value stops and asks the Owner. | #56 waited overnight for the 1a to 1d split. This names which class applies and never loosens a gate (AGENTS rule 15). | Low | Q31 |
| D61 | **Rigor tiers, strict and light** (rules: AGENTS.md "Rigor tiers"). Strict: P2 to P6 and #152. Light: P1, P7, P8, P9. The plan items that Q36 calls strict are carried by P2 to P6; the bundle split and the mutation limit are in the Owner's process message of the same day. Broad mutation runs are dropped; targeted mutation only in P3 (executor), P4 (tunable `k`) and P5 (assessments), at most 15 sign, order or delay mutants each. | About 260 mutants found 0 code defects and 8 test gaps in 2 runs; Codex found 1 unique bug in 15 PRs; the Advisor found at least 14 real defects. Keeps what caught defects and saves about 20 h. When the full check runs: D70. | Low | Q36 |

**Tolerance classes** (difference between model and `run_loop`, except the first row)

| Class | Applies to | Limit | Source |
|---|---|---|---|
| contact event | the scenarios listed in ADR-0003 D21, step h against h/2 | position 1e-3 m, quaternion 2e-3, body rate 4 rad/s | ADR-0003 D21 |
| 1a | position, whole 45 s first flight | 1e-6 m | #56 criterion 1a |
| 1b | motor command, until the first touchdown after takeoff | 3e-7 rad/s | #56 criterion 1b |
| 1c | motor command, after that touchdown | 3e-3 rad/s | #56 criterion 1c |
| 1d | discrete events | same value at every 0.25 ms step | #56 criterion 1d |
| 9 | external-wrench run of 2 s, no touchdown | motor command 1e-9 rad/s, position 1e-6 m, events as 1d | #56 criterion 9 |

Cause behind 1b and 1c: compiled `norm` was 1 ulp off interpreted `norm` (#56). #94 removed it in `ctrl`, but model and
`run_loop` are still not bit for bit (`tests/modelEquivalenceTest.m`), so 1b and 1c stay. Frozen free-flight tolerances (ADR-0001 D6) are unchanged.

## Requirements

| # | Decision | Why | Reversal cost: estimate (thread), not measured | Q |
|---|----------|-----|---------------|---|
| D62 | **Requirements live in a csv file**, linked by `TestTags`, with a text trace table. A dev script builds the `.slreqx` with `slreq.new` and `slreq.add` and links to test methods and line ranges, never to generated blocks. | `slreq.import` of csv and xlsx fails on Linux ("Unregistered target"); `createLink` to a test method or a line range works. Links to generated blocks break when their SIDs shift. | Low | Q4 |

## Visualization

| # | Decision | Why | Reversal cost: estimate (thread), not measured | Q |
|---|----------|-----|---------------|---|
| D63 | **Fixed plot set:** 9 panels in PX4 Flight Review order, exported as PNG and vector PDF. | The same layout every run lets runs be compared by eye and goes straight into the paper. | Low | Q18 |
| D64 | **3D replay after the run**, in MATLAB graphics, frame drawn from the `p_rotor` geometry. It plays in its own window, in real time, and MATLAB stays free meanwhile; a slow machine skips frames. A video at 30 fps (MP4, or AVI where MATLAB has no MPEG-4 writer) is written only on request. *(#259.)* There is also a live 3D view in MATLAB graphics, with the rotor positions from `config/`. It opens only when the user presses "Fly live in 3D", reads one display block that runs every 40 ms, and the run is then paced to real time. The run tools, campaigns and tests never open it. *(Owner, 2026-12-23.)* | No licence and no third-party mesh (ADR-0001 D13); a live view inside the 4 kHz loop would slow it, so this one samples at 40 ms and is off by default. | Low | Q19 |
| D65 | **Walkthroughs are plain-text live scripts in `examples/`**, outputs cleared before commit. | Plain-text `.m` diffs on GitHub (R2025a and later) and runs the model; `check` rejects files over 5 MB. | Low | Q20 |
| D66 | **New folders and module:** `examples/`, `config/scenario/`, `src/+viz/`. Owner of `models`, `viz` and `eval`: TanDatEmb. | AGENTS rule 12 and `docs/MODULES.md` need the decision; `eval` had no owner. | Low | Q17 |

## Build, cache and check speed

| # | Decision | Why | Reversal cost: estimate (thread), not measured | Q |
|---|----------|-----|---------------|---|
| D67 | **`buildfile.m` tasks** (dictionary, model, lint, test); `check` calls them and skips tasks whose inputs did not change. | `check` stays the name of the gate; a change in `src/` alone does not rebuild the model. | Low | Q22 |
| D68 | **Simulink `CacheFolder` and `CodeGenFolder` outside the repo**, set at project startup (#95). | A new session starts in 18.8 s instead of 78.3 s (model update 3.9 s instead of 62.9 s); `slprj/` and `.slxc` stay out of the repo. | Low | Q26 |
| D69 | **Faster check:** on a branch `buildtool` runs only the tests affected by the changed files; the full suite runs when D70 asks for the full check; tests run in parallel where PCT exists. Target about 5 min, to be measured. Until it lands, `check` always runs the full suite. | 1060 s for 629 tests is the largest wait per PR. | Low | Q34 |

## Process

| # | Decision | Why | Reversal cost: estimate (thread), not measured | Q |
|---|----------|-----|---------------|---|
| D70 | **Who runs what, and when** (rules: AGENTS.md "When to run `check`"). The thread runs the tests and pastes the output with the tested SHA. Every PR merges on its related tests. The full `check` runs for a change of the run pipeline (anything that can change what a simulation computes, logs or judges, with the data dictionary, the parameters and the gate) and before an important decision such as a tag or a release; for a pipeline change it runs before or after the merge, alone or shared by several PRs on a head that holds them all, in the next planned slot at the latest. A layout or UI change of an `.slx` needs no full check when `tools/model_dump.m` gives the same output and the L0 first flight log is the same bit for bit. The slot is the time when the 5-hour usage limit is close. A failure gets a fix or a revert that the Owner approves, and no other PR merges until then. *(Owner, chat of 2026-12-24, #239. Was, 2026-12-22: one full check on the final head of each strict PR and one on `main` each evening after light PRs.)* | The full check grew from 18 to 30 min (2026-12-22) to 1 h 35 min to 2 h 03 min (2026-12-24, 1241 and 1239 tests), and layout PRs cannot change a result. Cost: `main` can hold a fault from a pipeline PR until the shared run, and a layout fault that `model_dump` misses shows only then. | Low | Q28 |
| D71 | **Bundles:** one bundle issue = one branch = one PR. The issue names its modules and the thread touches only those; one commit range and its own acceptance rows per item. Nine bundles, P1 to P9; #151 and #152 are single issues beside them, and P8 (#102) ships as two PRs, shortcuts after #152 and live scripts after #98 (Owner's order of 2026-12-22). #94 goes into P3, #79 into P4, #33 into P2 (this ADR); the fidelity ladder table goes into #59. This replaces the separate question of issue size (Q29). | Owner reviews drop from 21 to 9 and waits on the main lane from 6 to 2. The cost is a larger diff per review. P3 carries #94 because `sqrt(dot)` brings model and `run_loop` back to bit-identity, which simplifies its gate. | Low | Q29, Q37 |
| D72 | **Review slots at 11:00 and 16:30** (Asia/Ho_Chi_Minh). The merge-or-fix verdict of the Owner's external reviewer is posted before each slot. One Owner message may say "merge" for several named PRs. While a PR waits, its thread may continue on a local branch from the PR head and opens the next PR only after the merge. | Keeps the Owner's focus blocks (9 to 11, 14 to 16) free and cuts merge messages from 9 to about 4. Stacked PRs would need a force-push, which AGENTS rule 13 forbids. | Low | Q38 |
| D73 | **At most 2 MATLAB processes at once on the laptop**, each in its own worktree with its own cache folder. | 15.3 GiB RAM and 14 cores. Whether the licence allows concurrent sessions is still unread (D74). | Low | Q32 |
| D74 | **The Owner reads the licence type** (Help > Licensing: Standard, Academic, Student or Home) and notes it. Open until then. | Home and Student licences carry use limits, and the journal dataset depends on the answer. | High if the dataset is published first | Q35 |

## Amendments to earlier ADRs

| ADR row | Was | Becomes |
|---|---|---|
| 0001 D7 | the `.sldd` is generated from `config/` and `icd/`; tunables are `Simulink.Parameter` | the dictionary holds buses, enums, the ConfigSet, signal objects and variant selectors (D77, D78, #151), no parameter values; the model reads `p` and `k` from its model workspace (D51, D52). Changed in place. |
| 0001 D11 | the Owner runs `check` on the branch before merge | the thread runs the related tests on every PR and the full check for pipeline changes and before an important decision such as a tag (D70). Changed in place. |
| 0001 D17 | "merge" in chat for that specific PR | one message may name several PRs, each by name (D72). Text unchanged: a named PR is still a specific PR. |
| 0004 D25 | `DocUnits` holds the unit string | the unit-string rule (D53). Changed in place. |
| 0005 D35 | `propeller_model_valid` has the unit "-" | the unit is `""` (D53) |
| 0001 D9 | no Variant Subsystem until a second implementation exists | Variant Subsystems allowed for swappable parts, enum control (D77, #151). Changed in place. |
| 0005 D31 | level enum dispatched in code, no Variant Subsystem | the same enum also selects the variant choice in the model (D77, #151). Changed in place. |
| 0005 D33 | one MATLAB Function block for the whole rotor | one block per physical step, each over the rotor array (D76, #151). Changed in place. |

Confirmed unchanged: 0001 D6, D8, D10, D13 and D15, 0003 D21.

Revisit when: a fidelity level or a bridge needs model reference (D46); the licence type
limits publication (D74).
