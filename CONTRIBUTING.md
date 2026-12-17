# Contributing

Applies to people and AI agents equally. Hard rules for agents and the advisor protocol: `AGENTS.md`.

## Flow
`issue -> branch -> check -> advisor review -> push -> PR -> owner runs check -> squash merge`

1. Take an issue (template `task`): goal, measurable acceptance criteria, module, estimate.
2. Own worktree: `git worktree add ../uav-control-research-<issue#> -b <type>/<issue#>-<slug>`.
3. Small commits, Conventional Commits.
4. `matlab -batch "addpath('tools'); check"` must pass (agents without MATLAB write `check: NOT RUN`).
5. Advisor reviews the local commits (`docs/ADVISOR_REVIEW.md`); fix or reject every finding.
6. Push, open the PR from the template. PR title = the Conventional Commit line (it becomes the squash commit).
7. Owner checks out the branch, runs `check`, reviews, squash-merges. Branch is deleted on merge.

## Commits
`type(scope): summary`, <= 72 chars, imperative.
Types: `feat fix docs refactor test chore perf`.
Scopes: `plant propulsion power env sensors estimator ctrl alloc nav commander logger icd tools docs`.

## Estimates
Every issue carries an estimate (h). For tasks the owner does personally, record the actual (h) in the PR and
compare weekly; adjust the next estimates by the observed ratio.

## Decisions
Anything that changes `icd/`, frames, units, solver, MATLAB release, roles or folder layout is a decision:
issue labelled `decision`, ADR written/updated, owner approves, then implement.
No `vN` file names; git history is the version.

## Weekly hygiene (owner, ~10 min)
- Close abandoned PRs, branches and worktrees (`git worktree prune`).
- Review estimate vs actual.
- Check that open issues still map to the current milestone in `docs/ROADMAP.md`.

## After clone
```
git config core.hooksPath .githooks
```
Hooks are a local guard only; the hard guard is the GitHub ruleset on `main`.
