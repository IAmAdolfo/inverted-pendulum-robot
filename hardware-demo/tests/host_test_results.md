# Host test results

Append-only record of reported local host tests. Do not mark unexecuted tests as passing.

## 2026-11-29 — controller optimization

- Command: `py -3 hardware-demo/tests/run_host_tests.py`
- Diagnostic runner commit: `8da57f11eeef6fc9c4492f2b79d3aa7fd4ec1c10` (exact local HEAD not independently verified).
- Result: FAIL — compilation, first configuration (`enabled=0 scope=0 feedback=0 embedded_precision=0`).
- Compiler: MSVC; exit status 2.
- Reported errors:

```text
demo_core.c(157): error C2039: 'jog_profile': is not a member of 'DemoCore'
demo_core.c(179): error C2039: 'jog_profile': is not a member of 'DemoCore'
demo_core.c(425): error C2039: 'jog_profile': is not a member of 'DemoCore'
demo_core.c(426): error C2039: 'jog_profile': is not a member of 'DemoCore'
demo_core.h(21): note: see declaration of 'DemoCore'
subprocess.CalledProcessError: host-test.cmd returned non-zero exit status 2.
```

- Root cause: missing `jog_profile` member in `DemoCore`.
- Fix: commit `1636ff89440dabf8d7e1e2a15473324d684f723b` declares `unsigned jog_side, jog_profile;`.
- Retest: PENDING. No subsequent configurations or runtime assertions were executed in the reported run.
- Detailed local diagnostic output: `hardware-demo/build/host_regression.json`.
- Remaining: full host regression, dashboard/protocol audit, controller tuning, stationary recovery, turning displacement, final trajectory validation.

## 2026-11-29 — retest at 9994a79

- Compilation completed; jog_profile fix verified by subsequent test execution.
- Standard / embedded precision: ideal recovery 10/14 each; friction recovery 2/14 each.
- Ideal course PASS (46.74 / 46.80 s, final 12.994 m).
- Friction course FAIL: 120 s timeout, 4.916 m, fault 4, reported peak current 1.353 A; waypoint settling not achieved.
- Dual odometry PASS; precision grid PASS (4375 cases, peak absolute difference 2.76993293e-06).
- MSVC C4244 warning in shared/rover_dynamics.c:62 (double to float).
- Next: investigate near-zero friction/settling; preserve current limits and acceptance criteria. Physical board validation pending.


## Controller regression candidate — b739b10

- Changes: restore raw motor velocity feedback and undamped pitch correction (09a401f), then fade corrective acceleration feedforward below 0.15 m/s (b739b10).
- Acceptance: preserve ideal recovery/course performance; improve friction recovery and first-waypoint settling; retain current and fault limits.
- Host regression: **PENDING — not executed or reported yet.**
- Hardware validation: pending host regression review.
- Previous reported baseline: ideal recovery 10/14, friction recovery 2/14, ideal course PASS, friction course FAIL at 120 s, peak estimated friction-course current 1.353 A.

## 2026-11-29 — latest user-reported host output

- Exact tested HEAD not established from supplied output; do not attribute results to a specific candidate without confirmation.
- Friction course FAIL: 120 s, fault 4, final 4.916 m, peak modeled current 1.353 A; first-waypoint dwell remained zero at timeout.
- Friction recovery at -1 deg, 11.1 V: FAIL; final-five-second maxima lean 1.1635 deg, rate 3.9022 deg/s, position 0.0848 m, speed 0.1913 m/s. Zero-angle case PASS.
- Dual odometry, yaw allocation, trajectory integration, fault rejection and precision grid PASS (4375 cases, peak absolute difference 2.76993293e-06).
- MSVC C4244 warnings remain at rover_dynamics.c lines 24 and 62.
- No demonstrated improvement in friction-course acceptance. Preserve existing acceptance and current limits; hardware validation pending.

## Candidate 7f3129b — persistent friction rejection

- Both motor PI paths: Ki 0.3 -> 2.0, integral bound 0.5 -> 1.1 V, remove leakage; retain existing anti-windup, current envelope and slew.
- Hypothesis: persistent velocity error can build sufficient voltage to reject friction. Risk: retained integral may increase overshoot or reversals; evaluate strictly against baseline.
- Host regression: PENDING. Hardware validation: PENDING. Do not deploy before review.

## Latest reported regression — persistent integral candidate

- Exact tested HEAD not independently confirmed.
- Friction recovery at -1 deg, 12 V: FAIL; final-five-second maxima lean 1.6987 deg, rate 6.6291 deg/s, position 0.0873 m, speed 0.2610 m/s; 20 reversals per side.
- Previous comparable case: 1.1635 deg, 3.9022 deg/s, 0.0848 m, 0.1913 m/s; 7 reversals per side.
- Decision: reject persistent high-gain integral; do not flash. Restore bounded leaky integral and evaluate damping separately.

## Verified regression — 1213e8988a16bd02e0bbb0b37b3dfce2a000237d

- Log timestamp: 2026-11-29T22:01:43.803367+00:00.
- Friction course FAIL at 120 s, fault 4, final 5.078 m, peak estimated current 1.347 A, dwell zero; final heading error -4.3411 deg.
- Previous 045609d course FAIL at 4.915 m, 1.352 A. No demonstrated settling improvement; endpoint error alone is not a pass.
- Protocol, scope and odometry checks passed. Hardware deployment remains pending.

## Regression 98924a40b3ed157b58b6b8d3485f4b08c6ab5fe6
- Ideal course PASS 46.95 s, 12.996 m, peak 0.291 A.
- Friction course FAIL 120 s, fault 4, 5.051 m, peak 1.356 A, dwell zero; final heading error about -5 degrees, speed 0.15 m/s.
- Stationary damping alone does not resolve settling. Hardware validation pending.

## Stationary comparison sweep — user reported
- All eight configurations: ideal settling 10/14, friction settling 2/14, ideal course PASS, friction course FAIL fault 4.
- Peak estimated current 1.355–1.356 A; score range 456.87–467.33.
- Best: position gain 2, damping 1, feedforward fade disabled. No acceptance improvement; reject deployment based on this sweep.
