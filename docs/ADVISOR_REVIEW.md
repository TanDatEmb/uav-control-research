# Advisor review

The Advisor is a different model from the Implementer. Goal: a second angle, not agreement.
Read-only. Output is text; the Implementer pastes it into the PR.

## Request (Implementer fills, gives to the Advisor with the diff)
```
Issue: #<n> <title>
Module/scope: <scope>
Acceptance criteria: <copy from issue>
Relevant ADRs / ICD buses: <list>
Diff: git diff main...HEAD   (local, not pushed)
check: <paste summary | NOT RUN>
Attack hardest on: <1-3 areas you are least sure about>
```

## Advisor checklist (be adversarial)
1. Each acceptance criterion: is there evidence (test or output), not just a claim?
2. Vacuous tests: would the test still pass if the behaviour were wrong? Ask for one deliberate break that makes it fail.
3. Frames, signs, units, quaternion order against ADR-0001. Any inline rotation or conversion outside `src/+frames/`?
4. Truth separation: any path from a `*_groundtruth` topic or `plant_state` to ctrl/alloc, or to the estimator other than `estimator.truthToEstimate`?
5. Touched `icd/`, ADR, AGENTS, MODULES without a `decision` issue?
6. Scope: files outside the module, new folder/tool/dependency, drive-by edits.
7. Hidden constants, string selectors, unseeded randomness, `rng shuffle`.
8. Numerics: solver, step size, quaternion normalisation, algebraic loops, rate transitions.
9. Clutter and hygiene: binaries, generated files, branch name, commit/PR title format.
10. What breaks first when this meets PX4 SITL data or a real log?

## Response (Advisor)
```
Verdict: PASS | PASS-WITH-FOLLOWUPS | BLOCK
Findings:
- [Blocker|Major|Minor] <file>:<line> — <issue> — <suggested fix>
Not reviewed / assumptions: <what you could not verify>
```
Blocker = must fix before push. Major = fix or reject with reason. Minor = optional.

## Disposition (Implementer records in the PR)
For every finding: `fixed` | `rejected: <reason>` | `follow-up: #<issue>`.
