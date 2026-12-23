# Contributing

Applies to people and AI agents equally. Hard rules for agents and the advisor protocol: `AGENTS.md`.
New here? Run the example in the [README](README.md#try-it) first, then read [`docs/ROADMAP.md`](docs/ROADMAP.md) for what is next.

## Flow
`issue -> branch -> check -> advisor review -> push -> PR -> squash merge`

1. Take an issue (template `task`): goal, measurable acceptance criteria, module, estimate.
2. Own worktree: `git worktree add ../uav-control-research-<issue#> -b <type>/<issue#>-<slug>`.
3. Small commits, Conventional Commits.
4. Run what the issue's tier asks for (`AGENTS.md`, "When to run `check`"); it must pass (no MATLAB: `check: NOT RUN`).
   - full: `matlab -batch "addpath('tools'); check"`
   - only the tests affected by the changes since `origin/main`: `matlab -batch "addpath('tools'); check(Mode='affected')"`
5. Advisor reviews the local commits (`docs/ADVISOR_REVIEW.md`); fix or reject every finding.
6. Push, open the PR from the template. PR title = the Conventional Commit line (it becomes the squash commit).
7. Owner reviews (may rerun `check`) and squash-merges, or says "merge" to the agent. Branch is deleted on merge.

## Writing documentation
Rules for README, ROADMAP, `docs/` and the help text of tools. Learned from the READMEs and guides of MuJoCo, JAX, the Anthropic and
OpenAI SDKs, ROS 2 and PX4.
1. **First screen:** what it is, who it is for, what works and how to run it, before any background.
2. **One command that runs.** Show it as a copy-paste block, with the time it takes where that is measured.
3. **Keep the kinds of text apart:** how to do it (README, CONTRIBUTING), reference (`icd/`, `docs/MODULES.md`, `docs/requirements.csv`),
   design (`docs/PLANT_ARCHITECTURE.md`), plan (`docs/ROADMAP.md`), reasons for a choice (`docs/adr/`).
   Link to the other kinds; do not copy them.
4. **Say what does not work.** A status table of what exists has a "Not yet" column. A feature on an open branch is not documented as present.
5. **A measured number carries its date and what it ran on** (or the issue that has them). A value that is an estimate or a prediction says so.
6. **Short, active sentences,** one idea each. Spell out an abbreviation at first use. One word for one thing within a document.
7. **A picture when it saves a paragraph:** a diagram of the signal flow, a plot of a flight.
   A plot comes from a run or a script that its caption names. It stays under 500 KB (SVG for diagrams, PNG for plots) and its file name says what it shows.
   A Mermaid block is fine for a block diagram.
8. **Layout:** one `#` title, sentence-case headings, tables for lists of parallel facts, code in fenced blocks with a language tag.
   Start each sentence of new text on its own line, so that a diff shows what changed.
9. **Docs synced:** a PR that changes behaviour updates the documents that describe it (`AGENTS.md`, "Labels, milestone and document sync").

## Commits
`type(scope): summary`, <= 72 chars, imperative.
Types: `feat fix docs refactor test chore perf`.
Scopes: `plant propulsion power env aero sensors estimator ctrl alloc nav commander logger icd models eval viz frames util tools docs`.

## Estimates
Labels, milestone and document sync: `AGENTS.md`.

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
