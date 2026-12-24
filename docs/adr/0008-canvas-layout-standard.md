# ADR-0008: Canvas layout standard of the frozen model

Status: **Proposed**; becomes accepted when the Owner merges it (decision issue #238, item C1 of Simulink v1.1). The Owner approved the
plan on 2026-12-24 ("Duyệt v1.1") and its rules A1 to A13, I1 to I9, K1 to K6 and W1 to W6 (W5 as revised) in chat the same day.
The wording and the numbers marked "drawing" are the Implementer's and open to the Owner's review.
Scope: where blocks, lines, tags and dots sit, how they are coloured and labelled, and how a script decides each rule, on
`models/uav_first_flight.slx` of `release/simulink-v1` (ADR-0006 D80). Rows are the target state; the lint (C3, #242) tests each row
with one seeded fault. Source: plan sections 14 to 21 (Claude Doc, 2026-12-24); the sizes and colours come from `layout/v2_drawings/target_csv` and its drawing scripts (48 pages, approved 2026-12-24; the files are not part of the repo). Where a plan rule and the drawing differ, the drawing wins (D6).

## How a rule is decided

| # | Decision | Why |
|---|----------|-----|
| D1 | **Units.** Pixels are Simulink canvas units at 100 % zoom. Edges and port positions are read with `get_param` (`Position`, `PortHandles`, line `Points`). An item is **level** with a port when the vertical distance of its centre from the port is at most 1 px. **Text width:** 6 px per character on tags and labels, 4.3 px per character inside blocks (measured on the Gate 0 pictures, real rendering may differ by a few percent). Colours compare as `[r g b]` with a tolerance of 1/255. | A script needs numbers, and Simulink spaces ports evenly with fractional positions. |
| D2 | **One row per rule below, with a seeded fault** that makes the lint give that rule's id and no other. A row whose fault is "none" is covered by the rule it names (A12, I9, K6). Q2 and Q10 are process rules and have no fault. | C3 is tested on a fixture with one fault per rule. |
| D3 | **MAB column.** An active id is cited only if it is in the R2025b check set (`resources/ModelAdvisor/en/jmaab.xml`, JMAAB v5.1, 137 check titles, check ids `mathworks.jmaab.<id>`), which is what `tools/dev/model_advisor_report.m` runs. **(retired)** marks an id only in `styleguide.xml` (`mathworks.maab`, not run by that tool), cited for traceability. **own** = no MAB check, or the rule is stricter: the lint is the test. `jc_0653`, `db_0142`, `na_0004` and `jc_0061` exist only in the retired list, and `jm_0002` in neither, so the plan's earlier citations of them are corrected here. | The report must name checks that exist. |
| D4 | **Q2 ratchet.** The lint counts findings per page and rule in `tests/baselines/layout_lint.csv`. (a) A new or changed block (path new, or `Position` or any parameter different from the base of the PR) has 0 findings. (b) Per page and rule the count never rises, and a tidy PR lowers the baseline in the same PR. (c) At the end of milestone Simulink v1.1 every count is 0, except W6, which stays at its listed pairs. (d) Two warnings, outside the ratchet: **L03** page frame (the content box of all items has an aspect of 1.3 to 1.9, and blocks cover at least 0.25 of it on pages with 5 or more functional blocks, that is blocks that are not routing blocks, areas or notes) and **L12** names (every block has `ShowName` on and its name below the block). | Old pages are tidied one PR at a time, new work starts clean (Owner, Q2). |
| D5 | **Q10 report.** `tools/dev/model_advisor_report.m` runs the MAB checks and saves the report on every `.slx` PR. It is never a gate and never in `check` (ADR-0006 D39, D40; AGENTS rule 12). Known deviations of this ADR, listed in the report and not fixed: W4 against `na_0011` b (an Inport feeds a Goto), W6 against `jc_0171` a. | MAB is a second opinion; the Simulink Check licence is not a reader's. |
| D6 | **Later section wins** where plan sections differ: K3 "tags light grey" is replaced by TC; the group order of A12 by I3 (its tie-breaker stays); the spacing of A5 and A6 (20 px) by A9 (25 px); I9 by W1 and W2 (§19 applied them to the flight software page); the 26 `jc_0171` deviations of §19 by the 24 of W6; the width 340, the height floor 120, the terminal columns and the icon box of plan §14 to §16 by what the drawings measure (A2, A4, A13, IC). | Sections 14 to 16 were written before 17 to 20. |
| D7 | **Page classes.** *Flow* page: every other page (rules apply as written). *Variant container* (9 pages, no lines): only A8, K1, K5, IC; inputs left, choices stacked, outputs right. *Dashboard* (`monitor`, `flight_analysis`): only A8, K1 and equal pitch of the widgets. | A container or dashboard has no chain, lines or tags. |

## Geometry (A)

| Id | Rule (the test) | MAB | Seeded fault |
|----|-----------------|-----|--------------|
| A1 | Functional blocks of one chain (joined by forward lines, back lines of W1 not counted) sit in one row in signal order: each left edge is right of the previous right edge, tops are equal (except a block placed by A11), and all rows of a page start at one left column. | `db_0141` a, b; own | swap two chained blocks; lower one top by 5 px |
| A2 | Width 380 (84 of 91 subsystems in the drawings; 340 for 6 and 180 for 1, listed in the targets table). Height of a functional block = `max(80, N_in × p_in, N_out × p_out)`, with N the port count of that side and p its pitch: 40 px, or the A9 pitch if a port of that side carries 2 or 3 items; equal for blocks of one row. The blocks whose drawn height differs (A11 blocks, flight_stack peers at 300 px) are listed in the targets table and may differ. | own | block 330 wide; peer 20 px taller |
| A3 | An input tag or Inport is level with the port it feeds, its right edge 40 px left of the block (of the Rate Transition, if A7 puts one there), and the tags that feed one column of blocks share one width, `ceil(widest "[name]" at 6 px per character / 5) × 5 + 30` (at least 90), so their left edges are equal. Does not apply to the W4 box. | `db_0042` a; own | tag 10 px above its port; one tag 10 px narrower |
| A4 | An Outport (10 × 10 dot or 30 × 14 block) or Terminator on an output is level with the port and its left edge is 60 px right of the block (123 of 126 Outports and all 67 Terminators in the drawings). | `db_0042` b; own | Outport 25 px under its port |
| A5 | An output with a dot and a tag: dot as A4; the Goto 140 px right of the block (A13) and one A9 spacing (25 px) under the dot; the branch point 30 px right of the block. | own | tag left edge 10 px off the dot's |
| A6 | An output that continues by line keeps the port y until the gap between areas (between block columns on a page without areas); every segment is horizontal or vertical; at most 2 bends, none inside an area. Its dot and tag sit 25 and 50 px under the line (A9). W1 back lines and the top-page lines listed by the drawings (4 bends) are exempt. | `db_0141` c, `db_0032` e; own | a slanted segment; a bend inside an area |
| A7 | A Rate Transition or Unit Delay is centred (D1) on the y of the port it serves. An output Unit Delay has its left edge 60 px right of the block, an input Rate Transition its right edge 60 px left of the block. The Rate Transition of the W4 box is exempt. | own | delay 15 px off its port |
| A8 | The left and right edges of every block, tag and area, and the top and bottom of functional blocks and areas, are multiples of 5 px. Top and bottom of routing blocks and tags are exempt, since they follow the ports (D1). | own | block at x = 1002 |
| A9 | A port that carries two or three items (dot, tag, delay) has a pitch of 50 px (75 px for three) and the items sit 25 px apart, top to top. | `jc_0903` a (overlap); own | two items 10 px apart |
| A10 | Blocks in one column of a page (same index in the row chain of A1) share a left edge. | own | the second block of a row 10 px out of its column |
| A11 | A line between two neighbour blocks (W1), forward only, is straight (all points within 1 px of one y), except lines the targets table lists as bent. To make it straight a block may be sized below 120 px (`esc`, `ground_effect` 100 px) or placed at the input it feeds (`imbalance`), as the drawings show. The count of bent port-to-port lines never rises. | `db_0141` c, `db_0032` e; own | a neighbour line with 2 bends |
| A12 | Group of a port is I3. Inside a group, and on blocks I3 does not cover (physics), the order that keeps a line straight. | own | none (I3) |
| A13 | A Goto (output tag) sits 140 px right of the block (20 of 29 measured Gotos; the others, 60 px, are listed in the targets table); Unit Delays 60 px (A7). | own | Goto at 100 px |

## Interfaces (I)

| Id | Rule (the test) | MAB | Seeded fault |
|----|-----------------|-----|--------------|
| I1 | A signal crosses every subsystem border through a port, at every level. No Data Store Memory, Read or Write block, and every Goto has `TagVisibility` local. The name of an Inport or Outport, of the signal line (if named) and of the Goto tag of one signal are equal. | `jc_0161`, `na_0011` a, `jc_0602`; own | a Data Store Memory block; a Goto with scope global |
| I2 | `flight_stack` holds exactly six blocks: `estimator`, `mode_and_mission`, `position_loop`, `attitude_loop`, `rate_loop`, `allocation_and_output`, and each function row of `src/+models/firstFlightSchedule.m` sits inside the block named for it in the table below (delays: W5). So a producer read by several loops is a peer, and each loop shows its setpoint and feedback at its own ports. | own | `land_detector` inside `position_loop` |
| I3 | Ports of a subsystem in this order: setpoints, then feedback in state order (position, velocity, acceleration, attitude, angular velocity), then status flags, then previous-step values (`_prev`). Outputs: main command, status, values kept for logging. The group of a signal comes from one table in `tools/` keyed by signal name; a name missing from it is a finding. Order inside a group follows A12. | own | `actuator_armed` before a setpoint |
| I4 | A time series of the experiment (wind noise, wrench events, the reference timeline `k.air`) enters as a signal from a source block in `scenario`. No block outside `scenario` reads one of these fields. | own | a function block that reads `k.air` |
| I5 | A parameter is fixed for the run (vehicle, rotor, gains, step sizes, mission plan `k.flight_sequence`) and is not a port. It is read by field (`k.gains`, `p.rotor`) at the lowest block that uses it; no schedule row takes the whole `p` or `k`. | own | a row whose argument is `p` |
| I6 | Each function block shows on its icon (`MaskDisplay` text) a footer `<fields read, sorted> · state`, for example `k.gains · p.dt2 · state`, with `· state` only on blocks that keep state; it is generated from the schedule row and equals it. | own | footer with a field the row does not read |
| I7 | A constant is a Constant block named as its parameter field and showing its value, at the lowest page whose blocks read it. No block parameter reads an `ic.*` field except the initial condition of a state block. | `jc_0645` (related); own | a Constant block with a literal name; `ic.rotor` read |
| I8 | Per subsystem on a flow page: the Inports are exactly the signals its inner blocks read and do not make; the Outports are exactly the signals made inside and read outside or logged. | `jc_0171` b, `db_0081` (related); own | a port nothing reads; an input read inside with no port |
| I9 | Covered by W1 and W2 (D6): the forward chain estimator, mode, position, attitude, rate, allocation runs by lines between neighbours, the fan-out topics by tags. | own | none (W1, W2) |

| Block of `flight_stack` | Function rows inside (I2) |
|---|---|
| `estimator` | `estimator` |
| `mode_and_mission` | `flight_sequencer`, `land_detector` |
| `position_loop` | `takeoff`, `mc_pos_control` |
| `attitude_loop` | `mc_att_control` |
| `rate_loop` | `mc_rate_control` |
| `allocation_and_output` | `control_allocator`, `output_stage` |

## Colours and icons (K, TC, IC)

| Id | Rule (the test) | MAB | Seeded fault |
|----|-----------------|-----|--------------|
| K1 | A block that is not white has the fill of its role: flight software `#DDEBF7`; physics by domain: electrical `#FFF2CC`, mechanical and rigid body `#FBE5D6`, air `#F2EBDD`; experiment `#E2F0D9`; tools that are not simulated (monitor, analysis, settings) `#EDEDED`. The role of a block is that of its top-level ancestor; inside `vehicle`, electrical: `battery`, `battery_current_sum`, `esc`, `motor_electrical` and the battery and ESC variant choices; air: `air_density`, `body_aero`, `propeller_aero`, `ground_effect`, `vortex_ring`, wind, drag and atmosphere choices; mechanical: `rigid_body`, `motor_mechanical`, `wrench_sum`, `hub_wrench`, `imbalance`, `x_delay`; `truth_publisher`, `wind_and_truth`, `physics`, `vehicle` mechanical (full sets in the targets table). Tags follow TC. | own | a physics block in the flight software blue |
| K2 | An area is coloured by its rate group and its label equals the text `tools/canvas_values.m` makes for that rate (`{hzN}`, `{dtN}`; ADR-0006 D78 rule 9). Fill by rate group: 2 ms `#CCE2F7`, 4 ms `#DBEAFA`, 20 ms `#E8F2FC`; label format `Name  ·  500 Hz  ·  2 ms`. The W4 box is exempt. blocks inside keep their role colour. | own | a hand-typed rate in a label; two areas of one rate, two fills |
| K3 | Routing blocks (Inport, Outport, Rate Transition, Unit Delay, Terminator) are white. | own | a grey Unit Delay |
| K4 | The subsystems `truth_publisher` and `estimator` have `ForegroundColor` `#C0504D` (the red border), and no other block except a truth tag (TC) does (the one truth path of ADR-0004). | own | red border on `mc_pos_control` |
| K5 | No subsystem has a white fill. | own | a white subsystem |
| K6 | No stored fill encodes the rate; the rate colour is Simulink's sample-time view. | own (`jc_0604` checks shadows only) | none (K1 palette) |
| TC | A tag (Goto or From) is filled by the class of its signal: setpoint and command blue, estimate green, status flag yellow, physics quantity pink, parameter grey; a truth topic white with red border and red text. A `_prev` tag keeps the class of its signal. Fills `#BDD7EE`, `#C6E0B4`, `#FFE699`, `#EAD1DC`, `#D9D9D9`; truth text and border `#C0504D`. The class comes from the table of I3 (a name missing is a finding). Colour does not replace W1. | own | a pink tag on a setpoint |
| IC | Every subsystem except dashboards has an icon from `models/images`, read from `MaskDisplay` `image(...)` with its icon units; a missing file is a finding. The icon box is centred in the free band between the widest input label and the widest output label (each side plus 12 px), at most 0.6 of the block height and 90 px high, and overlaps no port label (D1 widths) and not the I6 footer. Variant choices and `_step` blocks use the picture of their parent; `mode_and_mission` that of `flight_sequencer`, `allocation_and_output` that of `control_allocator`; readouts that of `monitor` or `telemetry` (table in `tools/`). | own (`jm_0002` is not in R2025b) | icon file missing; port label under the icon |

## Line, tag or dot (W)

A path counts as a line between two blocks when it runs through Unit Delay, Delay or Rate Transition blocks only. Block pairs are ordered (producer, consumer).

| Id | Rule (the test) | MAB | Seeded fault |
|----|-----------------|-----|--------------|
| W1 | Two blocks that are neighbours in a row and exchange a signal have at least one line between them. If they exchange both ways, there is one line each way, and the back line runs under the row (below the bottom of every block of the row). | `jc_0171` a; own | a neighbour pair joined by tags only; a back line above the row |
| W2 | Every other signal between blocks of one page goes by tag, never by a line: not neighbours, another row, or a second consumer. The Goto sits at the producer's output (A4), the From at the consumer's input (A3). | `na_0011` a (scope, I1); own | a direct line between two non-neighbour blocks |
| W3 | A signal that enters or leaves a page is an Inport, Outport or bus element port placed by A3 or A4. No Outport is driven by a From, and no Inport feeds a Goto, except in the W4 box. | `db_0042` a, b; `na_0011` b, c; own | an Outport driven by a From |
| W4 | A page input read by two or more blocks goes from the Inport (and Rate Transition) into a Goto in the "Used by several blocks" box; the readers use From. The box is exempt from A3, A7, W3, W5 and K2. (Known deviation of `na_0011` b, D5.) | own | two readers on one Inport with no Goto |
| W5 (revised) | A Unit Delay sits on the page where its producer and all its consumers are peers: on the line between them, or, with several consumers, at the producer's output before its Goto; a Rate Transition at the consumer's input; both level with the port they serve (A7, A13). The W4 box is exempt from the Rate Transition rule. **Loop test:** with every subsystem treated as atomic, every cycle of a page contains a Unit Delay, Delay, Memory, Integrator, Discrete-Time Integrator or a slow-to-fast Rate Transition. For the whole model the compile with `AlgebraicLoopMsg = error` succeeds and `numel(Simulink.BlockDiagram.getAlgebraicLoops(model))` is 0. | `jc_0653` (retired); own | a delay inside the producer; a cycle with no delay |
| W6 | Block pairs that are not neighbours and are joined only by tags are listed with page and signal; the count never rises. Target at the end of v1.1: **24** (flight_stack 7, physics 4, rotor_group 13); C3 commits today's count (29 in plan §19) as the baseline. | own; `jc_0171` a lists the same pairs | one pair above the committed baseline |

## Settled from the drawings, and what is left

Read from `layout/v2_drawings/target_csv` (476 lines, 91 subsystems) and the scripts `auto.py`, `fs6.py`, `style.py`: width 380, height 40 per port, terminal columns 60 and 140, tag width formula, tag, role and rate colours, icon band, text widths 6 px and 4.3 px (the fonts of the drawing). Lines with a bend: 51 of 476 (26 with one, 18 with two, 2 with three, 5 with four).

**Targets table.** C3 (#242) derives `tests/baselines/layout_targets.csv` from `target_csv`: per block its drawn box (so A2 exceptions, the 340 and 180 wide blocks, the 60 px Gotos), the bent lines of A6 and A11, the physics domain sets of K1 and the icon table of IC. A value in it that differs from this ADR is changed here by a decision issue.

Still open, not in the drawings:

1. **Tag padding and real rendering.** The 30 px of A3 and the text widths are the drawing's, not Simulink's; C3 compares them with the real model.
2. **Port order inside a group** (the rate_loop input order of §17 is inner loop first) and the signal-name table of I3 and TC: C3 writes the table from the six-block table of §17; the Owner reviews it.
3. **`_prev` stacks** on rotor_group, where the drawings keep a 7 px smallest gap.
4. **MAB sub-letters** (a, b, c, e) are read from `jmaab.xml`; that `na_0011` b really fires on an Inport that feeds a Goto (W4) is confirmed by the C0 report of the release file before this ADR is merged.
