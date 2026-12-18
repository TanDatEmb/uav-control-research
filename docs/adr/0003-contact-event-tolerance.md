# ADR-0003: Step-convergence tolerance class for contact events

Status: **Accepted by the Owner** for the decision (chat, 2026-12-18; issue #34, option 1: keep it simple, a
separate tolerance class for contact tests, no event-located step splitting, no change of the 0.25 ms step).
The class numbers below were proposed by the Implementer from the measurements and become accepted when the Owner
merges this ADR (PR for #34).
Scope: only the tests listed in D21, whose scenarios touch down hard, hop or lift off. Free-flight and rest scenarios keep the
frozen tolerances of ADR-0001 D6.

| # | Decision | Why | Reversal cost |
|---|----------|-----|---------------|
| D21 | **Contact-event scenarios are compared at h and h/2 with their own tolerance class: position 1e-3 m, quaternion 2e-3, body rate 4 rad/s.** The class applies to the scenarios listed in `tests/runExperimentTest.m` (tilted 0.3 m drop, 0.5 m drop with drift and yaw, take-off with a roll torque; the test runs the take-off for 1 s) and to nothing else; a new contact scenario first gets a measured row in the table below. The frozen tolerances (position 1e-6 m, quaternion 1e-7, body rate 1e-7 rad/s) stay in force for free flight, rest on the ground and smooth in-contact motion: the level 5 mm drop (touch-down at 0.31 m/s, within the damping ramp, measured 1.6e-7 m), sliding and spin-down. The plant step stays 0.25 ms (D6) and the integrator stays plain ode4: no event location, no step splitting, no change of the contact law. The class numbers were calibrated once at about twice the worst measured difference and are never loosened later to pass a failing change. The class is a step-sensitivity and non-divergence guard on impact transients, not an accuracy claim: 4 rad/s is 42 % of the peak rate of the tilted drop (9.5 rad/s) and larger than the peak rate of the other two scenarios, so only the tilted drop makes the rate bound meaningful (see "What this does not claim"). The three tests also check that the intended event happens (touch-down and settling, or lift-off). | Fixed-step RK4 does not locate touch-down or lift-off, so the error there is event timing and does not shrink at the fourth-order rate. First flight needs rest, hover and smooth motion only (every acceptance scenario in `docs/ROADMAP.md`, First flight, starts in the air); spending complexity on landing accuracy now would delay it. | Low (tighten later, or add event location) |

## Measured (2026-12-18, `run_experiment` with `ground_contact`, friction on, differences h = 0.25 ms vs h/2; in brackets h/2 vs h/4)

| scenario | position m | quaternion | rate rad/s | peak rate rad/s |
|---|---|---|---|---|
| tilted drop, 0.3 m, 0.2 rad roll, 5 s | 5.2e-4 (2.9e-4) | 9.9e-4 (4.6e-4) | 1.96 (1.04) | 9.5 |
| 0.5 m drop, 0.1 m/s drift, 0.05 rad/s yaw, 1 s | 3.3e-4 (2.6e-4) | 3.8e-4 (5.1e-4) | 0.58 (0.65) | 1.2 |
| take-off, thrust 1.05 m g, 5e-4 N m roll torque, 3 s | 1.2e-4 (1.3e-4) | 4.1e-6 (4.3e-6) | 2.7e-6 (2.9e-6) | 0.1 |
| level drop, 0.3 m, 1 s (reference row, no test in this class) | 1.2e-4 (1.8e-4) | 0 | 0 | 0 |

## What this does not claim
- The error is event timing. For the tilted drop it roughly halves per step halving (first order: 5.2e-4 to 2.9e-4 m, 1.96 to 1.04 rad/s), for the other rows it varies with where the event falls inside a step and does not shrink monotonically. A tilted impact changes the body rate by 21 % of its peak between h and h/2. Do not quote impact rates, hop heights or landing attitude from this plant as results.
- Take-off and landing accuracy are not part of first flight (see above).

## Alternatives rejected (issue #34)
Event-located step splitting at touch-down and lift-off (code and tests in `plant`, more complexity); a wider damping ramp or a smoother contact law (changes the landing physics); a smaller fixed step (forbidden by D6 without a decision, and stiffness is not the limit); keeping only the level 5 mm scenario (leaves the contact path untested for tilt and take-off).

## Revisit when
A take-off or landing study, a land detector or a PX4 log comparison of touch-down is added: then add event location (a separate `decision` issue) and tighten this class.
