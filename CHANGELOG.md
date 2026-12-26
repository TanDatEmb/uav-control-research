# Changelog

Tags of the frozen Simulink model are `simulink-vX.Y.Z` on `release/1.1` ([ADR-0007](docs/adr/0007-release-versioning.md)).

## simulink-v1.1.1

Full check (grouped, 10 groups) passed on 10dc0ea, 1533 of 1533 tests; the tagged commit 0c4eaa1 has the same tree. Owner look at the UI by clicks: NOT RUN.

**Fixed**
- Analysis, replay and video show the last flight with the parameters it was flown with, also after a new choice in Settings (#322).
- "Greatest roll and pitch" in the analysis window counts every sample; it could miss a short peak between the drawn points (#322).
- The layout check refuses to read a file while another file of the same model name is loaded, instead of reading the loaded one (#322).
- Run no longer reports "Unable to evaluate expression 'k.flight_sequence.offset_m(3,2)'" for a flight that starts in the air: the two waypoint sliders are connected only when the flight has waypoints (#330).

**Changed**
- "Fly in real time" no longer stops for about 1.4 s at 0.25 to 0.5 s of flight: the work behind it (Simulink prepares its log at the first Dashboard tick) is done at t = 0, before the vehicle moves (#316, #249).
- A flight with stop time `inf` keeps the last 10 minutes of its log, the 4 kHz signals at 500 Hz (`in_contact`, which a lamp shows, from the start at 25 Hz), so memory and temporary files no longer grow by about 6.5 MB per second of flight. Every other flight logs as before (#316).
- Project home: a short first page and one live script per topic in `docs/live/`, each a chapter of theory with conventions, assumptions, derivation, a form for your own numbers and experiments that compare theory and model (#321).

## simulink-v1.1.0

Target: same flights and logs as v1.0.0 (L0 bit for bit), every page drawn to its target layout, and layout checks owned by the repo. All pages have landed; the known limits are below.

**Changed**
- Top page drawn to the target layout (#244); flight software split into six peer blocks (#245).
- Names shown on the canvas no longer carry `_g0` to `_g3` or `_prev`; log, bus and function-argument names keep them (#281).
- Replay runs in real time and the pages fit the window (#258, #259).
- The 3D view in a paced run draws only what it can afford and stays in real time after start-up (#249, see the hitch below).
- Every page drawn to its target: flight software, top, vehicle, physics, rotor group, wind, battery, experiment and monitor (#246 to #253). Gaps follow the length of the line names so no name runs into a tag, a port or a block (lint rule A4/A7 label room, ADR-0008).
- A flight longer than the 60 s wind noise table no longer stops with an index error: the table wraps (#260); a dev soak job runs an endless flight (`tools/dev/soak.sh`).
- Port order, parameter fields and the `hub_wrench` input of the function blocks (#276, first part).
- Own layout lint, ratchet gate and MAB report (ADR-0008, #242): `tests/layoutRatchetTest.m` fails when a page gets worse.

**Known limits**
- 49 layout rows stay on a named list in `tests/baselines/layout_moved.csv` (W6 tag pairs, I7 and I4 of the function blocks); the list may only shrink (#276).
- Chart pictures exported during a flight can miss some charts; the live screen was not checked.
- Start-up hitch: a paced run with signal logging on stalls about 1.4 s at 0.25 to 0.3 s of flight in about half the runs, then catches up (lag 0.06 s after 20 s). Only `SignalLogging off` removes it, and that drops `logsout`, so it is not the default (#249).
- MATLAB stopped once during a live run with a crash in the Dashboard observer (#260); the cause is unknown and an endless flight did not reproduce the exit.
- The full `check` needs MATLAB Coder (#111). Full check (grouped, 10 groups) passed on 08931f0, 1459 of 1459 tests; the tagged commit differs from it in documentation only. Owner look at the UI by clicks: NOT RUN.

## simulink-v1.0.0

First tag: the model `uav_first_flight.slx` with layout and checks, settings block and a chart per motor. Full check passed, 1239 tests.
