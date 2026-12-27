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
   `models/uav_first_flight.slx` is its own source on every branch (ADR-0006 D80): it is edited in the Simulink window or
   by MATLAB commands on the file, never as text, and never rebuilt. `tools/build_first_flight_model.m` is only the record
   of how it began. A new block is one row of `models.firstFlightSchedule` and one block in the file, in the same PR.
   Every change of the file goes through a PR. Start from the freshly fetched `origin/<target>` and open a draft PR before
   the first edit: only one open PR per target branch may change the file, and the thread that opened it is the only
   editor until it is merged or closed.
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
    the codegen tests are the one exception: gates where Coder is licensed, skipped with a reason where it is not, D39).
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
1. The related tests pass (or `NOT RUN` is stated). See "When to run `check`".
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
| `check` | related tests before merge; a full check only as "When to run `check`" asks | same |

## Pace (ADR-0006 D72, D73)
- PRs ready for review are reported to the Owner for the 11:00 and 16:30 slots (Asia/Ho_Chi_Minh). While a PR waits, its
  thread may continue on a local branch from the PR head; it opens the next PR only after the merge (no stacked PRs).
- At most 2 MATLAB processes at once on the laptop, all threads together. Check what runs before starting one, and never
  stop a process you did not start.

## When to run `check` (ADR-0006 D70, Owner 2026-12-24)
The full check takes 1.5 to 2 h. It runs for a change of the run pipeline and before an important decision, not per PR.
1. **Every PR:** the related tests pass on the head before merge: `check(Mode="affected")`, plus the tests its issue names.
   A PR that changes only documentation runs the tests that read the changed files, if any. Rule 13 still holds.
2. **Pipeline change:** anything that can change what a simulation computes, logs or judges: `src/` code that a run calls,
   `icd/`, `config/`, the data dictionary, any model or controller parameter, the build script and the run tools in `tools/`,
   the limits and baselines, the gate (`tools/check.m`, the choice of tests), and an `.slx` change that rule 3 does not cover.
   It merges on rule 1 and also gets a full check, before the merge or after it, alone or shared with other PRs. If after:
   the PR says "full check: NOT RUN on this head, runs on <branch> with #..., by <thread>", and the run is on a head that holds
   all these PRs, in the next slot of rule 7 at the latest. In doubt it is a pipeline change.
3. **Layout or UI change of an `.slx`** (place, size, colour, icon, title, line route): no full check if all of these hold, and
   the PR shows them:
   - the output of `tools/model_dump.m` is the same before and after the change, both files loaded under the same model name;
   - the first flight at the L0 levels gives the same log bit for bit;
   - the related tests pass.
   `model_dump` holds only the name of the data dictionary: a PR that also touches the dictionary or a parameter is a
   pipeline change (rule 2). So is a PR with a changed dump.
4. **Other PRs** (docs, plots, developer tools, tests without a looser limit, new files that nothing existing calls and that
   hide no existing name, shown with a `git grep`): rule 1 only.
5. **Important decision:** a passed full check on the exact tree before an important decision, such as a tag or a release
   (ADR-0007 D1).
6. **After a failed full check:** a fix or a revert, which the Owner approves; no other PR merges until the failing tests
   pass on it.
7. **When:** plan a full check for the time when the 5-hour usage limit is close, so that it runs while the work waits. Start
   it detached, with its log and exit code outside `/tmp` and outside the repo. The PR or issue it covers records SHA, test
   count and duration.
8. **After a passed run:** no new run for documentation only (`*.md`, `docs/`; a test that reads the changed document runs
   again), nor for a merge of `main` with no conflict and no file changed on both sides. The PR names the tested SHA and shows
   the difference with `git diff --stat <tested SHA>..<head>`. Any other change runs again what rules 1 to 4 ask. The next
   full check covers the combination. Rule 5 has no exemption: its run is on the exact tree.

## Labels, milestone and document sync (#113)
Per issue and PR the overhead is labels, a milestone and one line "docs synced: yes/n/a". Set them with the flags of
`gh issue create` and `gh pr create`, which set neither by default.
1. **Issue:** at least one `module:<name>` label for the module of its scope (`docs/MODULES.md`, plus `tools`, `docs`, `viz`),
   `decision` when it is a decision (rule 4), and a milestone.
   `gh issue create --label module:ctrl --milestone "<title>" ...`
2. **PR:** the same labels and milestone as the issue it closes. `gh pr create --label module:ctrl --milestone "<title>" ...`
3. **Which module:** the module of the files the issue names; the most specific path wins (`tools/build_first_flight_model.m`
   and `src/+models/` are `module:models`; other `tools/` is `module:tools`; `docs/`, `README.md`, `CONTRIBUTING.md`,
   `AGENTS.md`, `.github/` are `module:docs`). No match -> ask the Owner.
4. No fitting label or milestone -> do not create one; say so in the issue and tell the Owner.
5. **Docs synced:** before a PR is ready, read the documents that describe the changed behaviour (`docs/MODULES.md`, ADR
   rows, `docs/ROADMAP.md`, `README.md`, `CONTRIBUTING.md`, help text) and write "docs synced: yes" in the PR, or "n/a" when
   none describes it. Rules 4 and 5 still apply: for a protected file or another module, open a follow-up issue and link it.
6. **ADR "Now:" notes:** a PR may delete a "Now:" note without a decision issue if its issue says so; the PR lists the removed
   lines and the commit that made the code match. The decision wording stays unchanged; a wording change still needs a
   decision issue.
7. **Table first:** when the Owner asks for a table first, create or change nothing on GitHub (issues, PRs, labels,
   milestones) until the Owner writes "duyệt".
8. **Whoever merges closes:** whoever merges a PR (Owner or thread) checks its issue in the same turn, on every branch, and
   closes it by hand, naming the PR, if GitHub did not (it does so only for a PR into `main` that says `Closes #N`). A
   criterion that is left over moves by rule 9, and the closing comment names where. The issue stays open, and the PR says
   `Refs #N`, while a port to another branch is due (one port PR per target branch, an exception to hard rules 1 and 2)
   or while `tests/baselines/layout_moved.csv` names it on `main` or a supported `release/X.Y` (`layoutRatchetTest` fails
   otherwise). Whoever merges the PR that removes its last row there closes it, if nothing else is left.
9. **One topic, one issue:** a small finding goes as a checklist line or comment into the open issue of its topic, if that
   issue still has work to do, covers the module (hard rule 5) and, for a protected file, is a `decision` issue (hard
   rule 4). Otherwise it gets an issue, as in rule 5, if it belongs to the version in progress. An idea for later gets no
   issue: tell the Owner, and it becomes a line in `docs/ROADMAP.md` with the next docs PR.

## Definition of done (every PR)
- Output of the related tests, and of the full `check` where "When to run `check`" asks for it on this head, run by the
  thread and pasted with the tested SHA.
  No MATLAB: `check: NOT RUN`, and the Owner runs it.
- Advisor review recorded in the PR.
- Labels and milestone set (same as the issue); "docs synced: yes/n/a" stated.
- Tests added/updated; each acceptance criterion stated pass/fail.

## When unsure
Stop and ask the Owner. Never guess a frame, a unit, a sign convention or an interface.
