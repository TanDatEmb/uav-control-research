# One-time repo setup (delete this file when done)

1. GitHub: repo `TanDatEmb/uav-control-research`, **public**, license **BSD-3-Clause** (`LICENSE` file is in the pack).
2. Clone, copy this pack into the clone (keep `.githooks` and `.github`).
3. README name and ADR-0001 status are already filled.
4. Bootstrap commit directly on `main` (hooks are not enabled yet, so nothing blocks it):
   `git add -A && git commit -m "chore: bootstrap project rules" && git push`
5. Only now: `git config core.hooksPath .githooks` (worktrees share it).
6. GitHub -> Settings -> Rules -> Rulesets -> new branch ruleset on the default branch:
   - Require a pull request before merging; require linear history; block force pushes; restrict deletions.
   - Required approvals: **0** (decided: one shared account, ADR-0001 D17). Merging is gated by the rule
     in `AGENTS.md` rule 13: the owner says "merge" in chat. This is a rule, not a lock.
7. Settings -> General -> Pull Requests: **squash merging only**, default to PR title, auto-delete head branches.
8. Labels: `decision`, `bug`, and one `module:<scope>` per row of `docs/MODULES.md`.
   Milestones `M0` ... `M6` from `docs/ROADMAP.md`; open the M0 issues from the `task` template.
9. Antigravity reads the root `AGENTS.md`; no `GEMINI.md` is kept (it would take precedence on conflict).
