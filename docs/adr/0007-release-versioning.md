# ADR-0007: Release versioning and tag names

Status: **Proposed**; becomes accepted when the Owner merges it (decision issue #240). Owner approved the rule on 2026-12-24 ("Duyệt v1.1").
Amended 2026-12-25 (#312): D1 names the branch `release/X.Y` instead of `release/simulink-vX` (Owner, chat of 2026-12-25); tag names are unchanged. D2 follows since #317.
Scope: which number a release bumps, and how tags and release milestones are named. Rows are the target state.

| # | Decision | Why |
|---|----------|-----|
| D1 | **Tags of a frozen model:** `simulink-vX.Y.Z` on `release/X.Y`, the stable branch of that minor version, annotated; the message names the head SHA and the test count of the full `check` that ran on it. `main` keeps `vX.Y.Z` of `docs/ROADMAP.md`; the two lines never share a tag. | `main` and a release branch have independent histories; one tag namespace would collide. |
| D2 | **MAJOR** when a name or unit in `icd/`, a logged signal name, or flight results outside the ADR-0006 D60 tolerances change, or a scenario, config field or `run_loop` argument is removed (e.g. a new bus layout, a new controller as default). A new MAJOR opens `release/(X+1).0`. | Anything a user loads, compares or scripts against breaks. |
| D3 | **MINOR** for new features or new structure with the logs bit for bit or within D60, and every repo tool and shortcut updated in the same PR (e.g. peer blocks, delays moved, launcher, live script, replay, lint tools). | Users keep working without change. |
| D4 | **PATCH** for layout, colours, icons, help text or docs only, with `model_dump` unchanged and L0 bit for bit (e.g. a page tidied to its drawing). | No behaviour can differ. |
| D5 | **Milestone titles** match the tag line: "Simulink v1.1" for `simulink-v1.1.0`. When a milestone passes, the Owner approves the tag. `simulink-v1.0.0` is the first tag of `release/simulink-v1` (#203). | One name from plan to tag. |
