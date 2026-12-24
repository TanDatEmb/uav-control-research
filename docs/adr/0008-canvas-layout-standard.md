# ADR-0008: Canvas layout standard of the frozen model

Status: **Proposed**; becomes accepted when the Owner merges it (decision issue #238, item C1 of Simulink v1.1). The Owner approved the
plan on 2026-12-24 ("Duyệt v1.1") and its rules A1 to A13, I1 to I9, K1 to K6 and W1 to W6 (W5 as revised) in chat the same day.
The wording and the numbers marked "drawing" are the Implementer's and open to the Owner's review.
Scope: where blocks, lines, tags and dots sit, how they are coloured and labelled, and how a script decides each rule, on
`models/uav_first_flight.slx` of `release/simulink-v1` (ADR-0006 D80). Rows are the target state; the lint (C3, #242) tests each row
with one seeded fault. Source: plan sections 14 to 21 (Claude Doc, 2026-12-24); the sizes come from `layout/v2_drawings` (48 pages, approved 2026-12-24).

## How a rule is decided

| # | Decision | Why |
|---|----------|-----|
| D1 | **Units.** Pixels are Simulink canvas units at 100 % zoom. Edges and port positions are read with `get_param` (`Position`, `PortHandles`, line `Points`). An item is **level** with a port when the vertical distance of its connection point is at most 1 px. **Text width:** 6 px per character on tags and labels, 4.3 px per character inside blocks (measured on the Gate 0 pictures, real rendering may differ by a few percent). | A script needs numbers, and Simulink spaces ports evenly with fractional positions. |
| D2 | **One row per rule below, with a seeded fault** that makes the lint give exactly one finding of that id. A rule that no script can decide has no row. The ids are the Owner's (A, I, K, W) plus TC, IC, Q2 and Q10. | C3 is tested on a fixture with one fault per rule. |
| D3 | **MAB column.** An id is cited only if it is in the R2025b check set (`resources/ModelAdvisor/en/jmaab.xml`, JMAAB v5.1, 137 check titles, check ids `mathworks.jmaab.<id>`), which is what `tools/dev/model_advisor_report.m` runs. **retired** = only in `styleguide.xml` (`mathworks.maab`, not run by that tool). **own** = no MAB check; the lint is the only test. | `jc_0653`, `db_0142`, `na_0004` and `jc_0061` exist only in the retired list, and `jm_0002` in neither, so the plan's earlier citations of them are corrected here. |
| D4 | **Q2 ratchet.** The lint counts findings per page and rule in `tests/baselines/layout_lint.csv`. (a) A new or changed block (path new, or `Position` or any parameter different from the base of the PR) has 0 findings. (b) Per page and rule the count never rises, and a tidy PR lowers the baseline in the same PR. (c) At the end of milestone Simulink v1.1 every count is 0, except W6, whose listed deviations may stay at their baseline. (d) `L03` (page frame: content box aspect 1.3 to 1.9, fill at least 0.25 on pages with 5 or more functional blocks) and `L12` (block names shown below the block, label box 5 px clear of other items) of plan section 2 report **warnings** only; they are not in the ratchet. | Old pages are tidied one PR at a time, new work starts clean (Owner, Q2). |
| D5 | **Q10 report.** `tools/dev/model_advisor_report.m` runs the MAB checks and saves the report on every `.slx` PR. It is never a gate and never in `check` (ADR-0006 D39, D40; AGENTS rule 12). Known deviations of this ADR, listed in the report, not fixed: W4 against `na_0011` b and c (an Inport feeds a Goto), W6 against `jc_0171` a. | MAB is a second opinion; the Simulink Check licence is not a reader's. |
| D6 | **Later section wins** where plan sections differ: K3 "tags light grey" is replaced by TC; A12 by I3 (the 6-block table of section 17 follows I3); the 26 `jc_0171` deviations of section 19 by the 24 of W6. | Sections 14 to 16 were written before 17 to 20. |

## Geometry (A)

| Id | Rule (the test) | MAB | Seeded fault |
|----|-----------------|-----|--------------|
| A1 | Blocks of one chain (joined by lines) sit in one row in signal order: each left edge is right of the previous right edge, tops are equal, and all rows of a page start at one left column. | `db_0141` a, b; own | swap two chained blocks; lower one top by 5 px |
| A2 | Width 340. Height = the largest sum of port pitches (40 px per port, A9 for more items) of the block, at least 120, equal for blocks of one row. Exceptions are listed by the drawings (open point 1). | own | block 330 wide; peer 20 px taller |
| A3 | An input tag or Inport is level with the port it feeds, its right edge is 40 px left of the block, and all tags of a page share one width (the widest name at 6 px per character), so their left edges are equal. | `db_0042` a; own | tag 10 px above its port; one tag 10 px narrower |
| A4 | An output with only a dot: the dot is level with the port, its left edge 60 px right of the block, or 140 px where the page has a delay column on that side (A13). | `db_0042` b; own | dot 25 px under its port |
| A5 | An output with a dot and a tag: dot level with the port, tag top 20 px under the dot top, same left edge; the branch point 30 px right of the block. | own | tag 30 px under the dot |
| A6 | An output that continues by line keeps the port y until the gap between areas, with at most 2 bends, none inside an area; its dot and tag sit 20 and 40 px under the line. | `db_0141` c, `db_0032` e; own | a bend inside an area; a slanted segment |
| A7 | A Rate Transition or Unit Delay is centred (D1) on the y of the port it serves, in a column 60 px from that port. | own | delay 15 px off its port |
| A8 | Block, tag and area edges are multiples of 5 px. (Port y follows from A2 and is not tested.) | own | block at x = 1002 |
| A9 | A port that carries two or three items (dot, tag, delay) has a pitch of 50 px (75 px for three), the items 25 px apart. | `jc_0903` a (overlap); own | two items 10 px apart |
| A10 | Blocks in one column share a left edge across rows. | own | one block 10 px out of its column |
| A11 | A line between two neighbour blocks (W1) is straight (all points within 1 px of one y) except lines the drawings list as bent (open point 2); the count of bent port-to-port lines never rises. | `db_0141` c, `db_0032` e; own | neighbour line with 2 bends |
| A12 | Superseded by I3 (D6). | own | none |
| A13 | Delays in a column 60 px right of the block; terminals (Outport, Goto, Terminator) in a column 140 px right of it. | own | Terminator at 100 px |

## Interfaces (I)

| Id | Rule (the test) | MAB | Seeded fault |
|----|-----------------|-----|--------------|
| I1 | A signal crosses every subsystem border through a port, at every level. No Data Store Memory, Read or Write block; every Goto and From has scope local, and a Goto and its From blocks share one page. Names of Inport, line and tag of one signal are equal. | `jc_0161`, `na_0011` a, `jc_0602`; own | a Data Store Memory block; a Goto with scope global |
| I2 | A producer read by two or more loops (estimator, mode and mission, land detector, allocation and output) is a peer of the loops on the page that shows them, not inside one loop. Each loop shows at its own ports every signal it reads that it does not make (I8). Producers and readers come from `src/+models/firstFlightSchedule.m`. | `jc_0171` a (related); own | `flight_sequencer` inside `position_loop` |
| I3 | Ports of a subsystem in this order: setpoints (outer loop first), feedback in state order (position, velocity, acceleration, attitude, angular velocity), status flags, `_prev` values. Outputs: main command, status, values kept for logging. A signal's group comes from its bus type through one table in `tools/` (a type missing from it is a finding). | own | `actuator_armed` before a setpoint |
| I4 | A time series of the experiment (wind noise, events, reference timeline `k.air`, mission `k.flight_sequence`) enters as a signal from a source block in `scenario`. No block outside `scenario` reads such a field. | own | a function block that reads `k.air` |
| I5 | A parameter is fixed for the run and is not a port. It is read by field (`k.gains`, `p.rotor`) at the lowest block that uses it; no schedule row takes the whole `p` or `k`. | own | a row whose argument is `p` |
| I6 | Each function block shows on its icon a footer `<parameters read> · state` generated from its schedule row; the footer text equals the row. | own | footer with a field the row does not read |
| I7 | A constant is a Constant block named as its parameter, showing its value, at the lowest level that uses it. No `ic.*` field is read as a constant. | own | a Constant block with a literal name; `ic.rotor` read |
| I8 | For each subsystem the set of ports equals the set of signals its inner blocks read and do not make; the number of whole `p` or `k` arguments is 0. | `jc_0171` b (unused inputs), `jc_0792`; own | a port nothing reads; an input read inside with no port |
| I9 | The estimator and the mode block publish by tags (W2). The command chain runs by lines between neighbours (W1). A signal that goes back to an earlier block goes by tag, except between neighbours that exchange both ways, where W1 asks for a line each way. | `na_0011`, `jc_0171` a; own | a forward command by tag between neighbours |

## Colours and icons (K, TC, IC)

| Id | Rule (the test) | MAB | Seeded fault |
|----|-----------------|-----|--------------|
| K1 | Fill by role: flight software `#DDEBF7`; physics by domain: electrical `#FFF2CC`, mechanical and rigid body `#FBE5D6`, air `#F2EBDD`; experiment `#E2F0D9`; tools that are not simulated (monitor, analysis, settings) `#EDEDED`. A block's role is that of its top-level ancestor, and for `vehicle` of the domain table in `tools/` (open point 3). | own | a physics block in the flight software blue |
| K2 | An area is coloured by its rate group and its label carries `{hzN}` and `{dtN}` tokens that resolve through `tools/canvas_values.m` (ADR-0006 D78 rule 9). Areas of one rate share one fill, areas of two rates differ; blocks inside keep their role colour (K1). | own | a typed rate in a label; two areas of one rate with two fills |
| K3 | Routing blocks (Inport, Outport, Rate Transition, Unit Delay, Terminator) are white. Tags follow TC. | own | a grey Unit Delay |
| K4 | `truth_publisher` and `estimator` carry a red border `#C0504D` and no other block does (the one truth path of ADR-0004). | own | border on `mc_pos_control` |
| K5 | No subsystem has a white fill. | own | a white subsystem |
| K6 | No stored fill encodes the rate: every block fill is one of the K1 colours or white. Rate colours come from Simulink's sample-time colour view. | own (`jc_0604` checks shadows only) | a block filled by its rate |
| TC | A tag (Goto or From) is filled by the class of its signal: setpoint and command blue, estimate green, status flag yellow, physics quantity pink, parameter grey; a truth topic white with red border and red text. A `_prev` tag keeps the class of its signal. The class comes from the bus type through the table of I3 (a type missing is a finding). Colours do not replace W1. | own | a pink tag on a setpoint |
| IC | Every subsystem has an icon from `models/images` (a missing file is a finding). The icon box lies in the middle third of the block width and does not overlap a port label (D1 widths). Variant choices and `_step` blocks use the picture of their parent; `mode_and_mission` that of `flight_sequencer`, `allocation_and_output` that of `control_allocator`; readouts that of `monitor` or `telemetry`. | own (`jm_0002` is not in R2025b) | icon file missing; label under the icon |

## Line, tag or dot (W)

| Id | Rule (the test) | MAB | Seeded fault |
|----|-----------------|-----|--------------|
| W1 | Two blocks that are neighbours in a row and exchange a signal have at least one line between them. If they exchange both ways, there is one line each way, and the back line runs under the row (below the bottom of every block of the row). | `jc_0171` a | a pair joined by tags only; a back line above the row |
| W2 | Every other signal between blocks of one page goes by tag: not neighbours, another row, or a second consumer. The Goto sits at the producer's output (A5), the From at the consumer's input (A3), scope local. | `na_0011` a | a Goto at a consumer |
| W3 | A signal that enters or leaves a page is an Inport, Outport or bus element port placed by A3 or A4, never behind a tag that crosses levels. | `db_0042` a, b; `na_0011` b, c | an Outport behind a Goto of another page |
| W4 | A page input read by two or more blocks goes from the Inport (and Rate Transition) into a Goto in the "Used by several blocks" box; readers use From. (Known deviation of `na_0011` b, D5.) | own | two readers on one Inport without the Goto |
| W5 (revised) | A Unit Delay sits on the page where its producer and all its consumers are peers, on the line between them; a Rate Transition at the consumer input; both level with the port they serve (A7, A13). **Loop test:** with every subsystem treated as atomic, every cycle of a page has a Unit Delay (or another block with state); for the whole model `Simulink.BlockDiagram.getAlgebraicLoops` returns 0 with `AlgebraicLoopMsg = error`. | `jc_0653` (retired); own | a delay inside the producer; a cycle with no delay |
| W6 | Pairs joined only by tags (no line between the two blocks) are listed with page and signal; the count is at most the baseline **24** (flight_stack 7, physics 4, rotor_group 13) and only falls. | `jc_0171` a (listed) | a 25th tag-only pair |

## Open points that only the drawings settle

1. **Heights.** A2 is a formula; the drawings fix exceptions, e.g. flight_stack blocks 300 px high so tags keep a 9 px gap (plan section 19), and whether the pitch of A9 enters the sum.
2. **Bent lines.** Which port-to-port lines stay bent (84 today, 15 in the drawings) is read from `layout/v2_drawings/target_csv/lines.csv`.
3. **Colours and names.** The domain of each physics block (K1), the fill of areas by rate (K2) and the six tag colours (TC) as RGB; the plan gives names only.
4. **Terminals.** Whether A4 (60 px) or A13 (140 px) holds for a dot on a page without a delay column.
5. **Widths.** Icon box size under 340 px width (IC) and the text widths of D1; the 6 px and 4.3 px are measured, not Simulink's own.
6. **Pitch of `_prev` stacks** on rotor_group (A9, A5 pairs) where the drawings keep a 7 px smallest gap.

The files of `layout/v2_drawings` were not in the thread's files when this ADR was written; C3 reads the numbers from them and a number that differs from this ADR is changed here by a decision issue.
