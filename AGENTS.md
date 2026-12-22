# AGENTS.md — rules for every contributor (human or AI)

Single source of truth; `CLAUDE.md` only imports it. Precedence: ADR (`docs/adr/`) > this file > any other doc.

## Roles
- **Owner** (human): decides, approves `decision` issues, may rerun `check` on any PR, merges
  (or authorizes the Implementer to merge, see rule 13).
- **Implementer** (default: Claude): writes code on a branch, opens PRs.
- **Advisor** (default: agy): independent reviewer, always a *different* model from the implementer.
  Read-only: never commits, pushes, opens PRs, or edits files in the implementer's worktree.
- **Drafter** (optional, default: agy): a model other than Claude may draft code for a module against
  tests the Implementer wrote and committed first. It edits only files under `src/+<module>/`, never
  `tests/`, `icd/`, `config/`, `docs/` (including `docs/adr/`), `AGENTS.md` or `src/+frames/`, and never
  stages, commits, pushes, merges or opens PRs. After the draft the Implementer checks that
  `git status --porcelain` lists only paths under `src/+<module>/`, and reviews the draft. A logic edit
  by the Implementer to a draft (anything beyond whitespace, comments and formatting) needs a separate
  non-Claude Advisor review. The pre-push Advisor review below still runs on the full diff, in a fresh
  session that is not the Drafter's, and covers what the Implementer wrote (tests, config, docs); that one
  review also satisfies the logic-edit review above if it ran after the edit.
  No non-Claude model available -> stop and tell the Owner; there is no Claude fallback.
- **Review bot** (optional, e.g. Codex): extra signal on the PR. Never a gate, never replaces the Advisor.

## Start of every session
1. Read this file, `docs/MODULES.md`, your assigned issue and the ADRs it links.
2. Work only on an assigned issue. No issue -> stop and ask. Do not invent tasks.

## Hard rules (all roles)
1. Never commit or push to `main`. One issue = one branch = one PR. A **bundle issue** (ADR-0006 D71) is one issue with
   several items: still one branch and one PR, with one commit range and its own acceptance rows per item.
   Branch `<type>/<issue#>-<slug>` (e.g. `feat/12-quat-integrator`), in your own worktree:
   `git worktree add ../uav-control-research-<issue#> -b <branch>`. Never switch branches in a shared checkout.
2. At most 2 open PRs per agent; no parallel branch for the same issue.
   Never abandon a PR: finish it, or close it with a comment saying why.
3. Commit message and PR title: Conventional Commits `type(scope): summary` (<= 72 chars).
   Types `feat fix docs refactor test chore perf`; scope = module in `docs/MODULES.md`.
   Never bypass hooks (`--no-verify`).
4. Do not edit `icd/`, `docs/adr/`, `AGENTS.md`, `docs/MODULES.md` unless the issue is labelled
   `decision` and the Owner approved it. A change in `icd/` needs an ADR update in the same PR.
5. Touch only files of your issue's module; a bundle issue names its modules and you touch only those.
   Need a change elsewhere -> separate issue.
6. Every `.slx` has one owner (MODULES.md); never edit one you do not own.
   Algorithms live in `src/` as code (functions / System objects); models only wire them.
   A model built by a script (e.g. `tools/build_first_flight_model.m`) is changed only through that script and a
   rebuild; never edit its `.slx` by hand or as text.
7. Controllers, estimators, allocators consume only ICD sensor/estimate buses. The truth topics
   (`*_groundtruth`, `plant_state`) go to logger and metrics only, plus the one allow-listed
   `estimator.truthToEstimate` (ADR-0001 D10, ADR-0004).
8. Frames, units, quaternion order: ADR-0001. All frame/unit conversions live in `src/+frames/`;
   never write an inline rotation or unit conversion elsewhere.
9. Every random source takes its seed from the scenario config. No `rng shuffle`.
   Same seed => bit-identical output.
10. Name by function, never by platform or vehicle (`obstacle_sector_map`, not `m350_map`).
    Vehicle specifics live in `config/vehicle/`.
11. Repo is public. No clutter (results, logs, caches, `slprj/`, `*.slxc`, `*.asv`, files > 5 MB),
    no license keys, no employer or third-party proprietary data or parameters.
12. No new top-level folder, tool or dependency without an issue. No add-on product (beyond MATLAB and Simulink) in
    `src/`, the model or `check`; dev jobs and test oracles that need one live under `tools/dev/` (ADR-0006 D39 to D41;
    the existing codegen tests are an exception until #111).
    Keep docs short; no summary or report files nobody asked for.
13. One shared GitHub account, so this is a rule, not a lock: an agent merges a PR **only after the Owner
    says "merge" in chat for that PR** (ask, then wait). One message may say "merge" for several PRs if it names each
    one. Agents never change repo settings or the ruleset, never bypass it, never force-push.
14. Never invent evidence. If you cannot run MATLAB, write `check: NOT RUN`;
    never paste output you did not see.
15. Never edit, weaken or skip a test to make it pass. If a test looks wrong, give the reason and get the
    Advisor's agreement before changing it. A tolerance may only be an existing class of ADR-0006 D60, applied with a
    written cause in the PR; a new class or a looser value -> stop and ask the Owner.

## Implementer: advisor review before every push
1. The tests the tier asks for pass (or `NOT RUN` is stated). See "When to run `check`".
2. Build the request from `docs/ADVISOR_REVIEW.md` (issue, acceptance criteria, `git diff main...HEAD`, ADRs).
3. The Advisor reviews the **local** commits, in a separate session, before they are pushed.
4. Fix or reject each finding with a written reason. One round; a second only after Blocker or Major fixes. Minor
   fixes need no re-review.
5. Push only when no Blocker is open. The PR records advisor, verdict, findings, disposition.
6. Advisor unavailable -> do not push; tell the Owner. Self-review is not a substitute.

## Rigor tiers (ADR-0006 D61; the issue states its tier)
| | Strict (P2 to P6: gate, ICD, dynamics, model, metrics) | Light (P1, P7, P8, P9) |
|---|---|---|
| Tests | first; golden or equivalence test where the model is touched | first |
| Advisor | 1 round, a 2nd only after Blocker or Major fixes | same |
| Mutation | only P3 (executor), P4 (tunable `k`), P5 (assessments); at most 15 sign, order or delay mutants each | none |
| Codex | once on the final head, never blocking | once if quota allows |
| `check` | full check by the thread, once, before merge | related tests by the thread; the evening check on `main` covers the rest |

## Pace (ADR-0006 D72, D73)
- PRs ready for review are reported to the Owner for the 11:00 and 16:30 slots (Asia/Ho_Chi_Minh). While a PR waits, its
  thread may continue on a local branch from the PR head; it opens the next PR only after the merge (no stacked PRs).
- At most 2 MATLAB processes at once on the laptop, all threads together. Check what runs before starting one, and never
  stop a process you did not start.

## When to run `check` (ADR-0006 D70, Owner 2026-12-22)
1. **Strict PR:** one full check, on the head with the final code, before merge. The Owner's own rerun is optional.
2. **Light PR:** the related tests only, before merge. Rule 13 (the Owner says "merge") still holds for every PR.
3. **`main`:** one full check each evening after light PRs were merged that day. A failure there gets a fix or a revert,
   and the Owner approves it.
4. **Documentation after a passed run** (`*.md`, `docs/`): no new run. If a test reads the changed document, run that test.
   The PR names the tested SHA and shows with `git diff --stat <tested SHA>..<head>` that only documentation changed.
5. **Any other change after the pass** (code, tests, config, `icd/`, models, comments included): run again what the tier asks.
6. **Merging `main` into the branch, or `main` moving on:** no new run if there is no conflict and no file changed on both
   sides. The next full check covers the combination.

## Labels, milestone and document sync (#113)
Set both when you create the issue or PR, not later. `gh issue create` and `gh pr create` set neither by default.
1. **Issue:** at least one label and one milestone. Labels: `module:<name>` for the module of the scope (the labels
   follow `docs/MODULES.md`), `decision` for a decision issue (rule 4). A type label (`bug`, `documentation`) may be added.
   Milestone: the Owner's current one for that kind of work; unsure -> ask, never leave it empty.
   `gh issue create --label module:ctrl --milestone "<title>" ...`
2. **PR:** the same labels and milestone as the issue it closes. `gh pr create --label ... --milestone ...`
   (`gh pr edit` fails on this repo; use `gh api -X PATCH repos/:owner/:repo/issues/<n>` with `labels` and `milestone`).
   Module label from the changed paths (the label of the files a PR touches, as in Autoware's path-based labeler, done by hand
   because this repo has no CI): `src/+<m>/`, `tests/<m>*` and `config/<m>/` -> `module:<m>`; `models/`,
   `tools/build_first_flight_model.m`, `src/+models/` -> `module:models`; `tools/`, `startup.m`, `buildfile.m` -> `module:tools`;
   `docs/`, `README.md`, `CONTRIBUTING.md`, `AGENTS.md`, `.github/` -> `module:docs`; `icd/` -> `decision` + `module:` of the
   bus owner. One label per module the issue's scope names (rule 5).
3. No fitting label or milestone exists -> do not create one; list the gap in the issue and tell the Owner.
4. **Before a PR is ready**, read every document that describes the changed behaviour (`docs/MODULES.md`, ADR rows and
   their "Now:" notes, `docs/ROADMAP.md`, `README.md`, `CONTRIBUTING.md`, help text) and update it in the same PR, or
   open a follow-up issue and link it. A "Now:" note stays until the bundle it names merges; the PR that merges it removes the note.
5. **Gap check** (run before marking a PR ready; the PR states the result):
   `gh pr list --state all --json number,labels,milestone --jq '.[]|select((.labels|length==0) or (.milestone==null))|.number'`
   and the same with `gh issue list`. Anything listed that you created is fixed first.

## Definition of done (every PR)
- Strict: full `check` output. Light: output of the related tests. Both run by the thread and pasted with the tested SHA.
  No MATLAB: `check: NOT RUN`, and the Owner runs it.
- Advisor review recorded in the PR.
- Labels and milestone set (same as the issue); documents that describe the change checked and updated, or follow-up issue linked.
- Tests added/updated; each acceptance criterion stated pass/fail.

## When unsure
Stop and ask the Owner. Never guess a frame, a unit, a sign convention or an interface.
