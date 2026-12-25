# Changelog

Tags of the frozen Simulink model are `simulink-vX.Y.Z` on `release/simulink-v1` ([ADR-0007](docs/adr/0007-release-versioning.md)).

## simulink-v1.1.0 (draft, not tagged)

Target: same flights and logs as v1.0.0 (L0 bit for bit), every page drawn to its target layout, and layout checks owned by the repo. Not all of it has landed; see below.

**Changed**
- Top page drawn to the target layout (#244); flight software split into six peer blocks (#245).
- Names shown on the canvas no longer carry `_g0` to `_g3` or `_prev`; log, bus and function-argument names keep them (#281).
- Replay runs in real time and the pages fit the window (#258, #259).
- The 3D view in a paced run draws only what it can afford and stays in real time after start-up (#249, see the hitch below).
- Pages of the flight software, top, vehicle and physics drawn to their targets (#246 to #248).
- A flight longer than the 60 s wind noise table no longer stops with an index error: the table wraps (#260).
- Port order, parameter fields and the `hub_wrench` input of the function blocks (#276, first part).
- Own layout lint, ratchet gate and MAB report (ADR-0008, #242): `tests/layoutRatchetTest.m` fails when a page gets worse.

**Still to land before the tag** (open issues of milestone "Simulink v1.1"): the remaining pages to their drawings (#249 to #253), the rest of the function block interfaces (#276).

**Known limits**
- Seven I7 rows and two I4 rows of the function blocks stay on a named list in `tests/baselines/layout_moved.csv` until #276 is finished.
- Start-up hitch: a paced run with signal logging on stalls about 1.4 s at 0.25 to 0.3 s of flight in about half the runs, then catches up (lag 0.06 s after 20 s). Only `SignalLogging off` removes it, and that drops `logsout`, so it is not the default (#249).
- MATLAB stopped once during a live run with a crash in the Dashboard observer (#260); an endless flight did not reproduce the exit, so it stays a known limit.
- The full `check` needs MATLAB Coder (#111). Full check on current `release/simulink-v1` and on the final tag head: NOT RUN. Owner look at the UI by clicks: NOT RUN.

## simulink-v1.0.0

First tag: the model `uav_first_flight.slx` with layout and checks, settings block and a chart per motor. Full check passed, 1239 tests.
