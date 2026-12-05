# Three-cone slalom

Implemented on `feature/cone-traversal`, based on validated controller commit
`9fec146ec95ff16ab4ea6f29bfcdaa5c463468ce`. The balance gains, shared balance
controller, motor allocator, yaw gains, time-warp algorithm and existing
watchdog/STOP protections are unchanged.

## Agreed course

Start at (0, 0), facing +X. Travel 5 m, turn right 90 degrees, travel 5 m,
then turn right 90 degrees. On this final straight the cone **centers** are
at 3 m, 4 m and 5 m: global coordinates (2, -5), (1, -5), (0, -5).
Each base is a 0.25 m square. The 1 m center spacing leaves 0.75 m between
base edges. This supersedes the earlier edge-spacing / extra approach plan.
Pass left, right, left relative to the direction of travel, maintaining at
least 0.15 m between the modeled rover footprint and each base.

The modeled footprint is 0.45 m long by 0.40 m wide, from the simulator.
The supervisor uses separate rest-to-rest travel and turn stages. It begins
the side approach at 2.1 m down the final straight, before cone 1, leaving
room for the unchanged controller's transient position overshoot. Nominal
side offsets are 0.7 m. Crossings are centered between cones, with turns
outside the cone row. Intermediate slalom stages enter settling within 0.3 degree of target heading.
During the existing 0.5-second dwell, a 0.5-degree exit band tolerates small
heading ripple. Any failed readiness check resets dwell and requires 0.3-degree
alignment again. Final hold remains at 0.1 degree; legacy course is unchanged.

Finish on the centerline at (-0.85, -5), facing -X. This places the rear
edge 0.5 m beyond cone 3's far edge. Require 30 continuous seconds within
the existing position/speed/lean/rate settling tolerances, with the original
0.1-degree final-heading tolerance and no allocator/yaw limiting. A failed settling check
resets the hold timer. Completion keeps the balance controller running;
STOP remains an explicit user action. Nominal software runs take about
eight simulated minutes, largely due to settling before each turn/travel.

## Running and telemetry

In the unified dashboard select **Full course + three-cone slalom**.
Simulation uses the shared C segment definitions through the native bridge.
In Hardware, apply trajectory settings and use updated firmware advertising
capability bit 8192. Ideal or Unloaded Motor feedback is required; the latter
requires dual encoder feedback. Old firmware is rejected for this new mode.
The old firmware trajectory mode 3 and legacy simulation course API remain
available for regression compatibility; the dashboard selects slalom mode 4.

Stages 1–5 cover the initial legs and approach; 6–17 cover the three cones;
18–20 align at the finish; 21 is the timed balance; 22 is complete/holding.
Labels describe these actual stages. The top view shows the fixed square
cone bases and rover footprint at the same metre scale.

The safety bar now handles simulation and hardware states. Faults and modeled
limits are red, slowdown orange, intervention/reduced headroom yellow, fresh
normal active control green, and inactive/unavailable telemetry grey. Text
accompanies color. Current remains **modeled**, not measured current protection.

## Cloud validation (November 30, 2026)

Commands from the repository root:

```bash
python -m unittest discover -s pc-sim -p 'test_*.py' -v
python hardware-demo/tests/run_host_tests.py
node hardware-demo/tests/test_model.mjs
node --experimental-vm-modules hardware-demo/tests/test_dashboard.mjs
node hardware-demo/tests/test_course_status.mjs
```

- Python discovery: **82 tests passed**, including full-course nonlinear
  simulation at initial lean/voltage (0 degrees, 12 V), (+1 degree, 11.1 V),
  and (-1 degree, 12 V). Minimum full-footprint gap across these cases:
  **0.173676 m**, evaluated at every 10 ms controller sample. All stages,
  timeout handling, hold reset, completion, finish pose and voltage bounds
  are checked. The four slalom tests were rerun after final telemetry edits.
- Firmware host runner: **12 C build/run configurations passed**: locked,
  enabled, scope, feedback, odometry and slalom tests, each with desktop and
  STM32-selected arithmetic. Both slalom virtual modes and synthetic dual
  encoder modes complete and retain balance; command limits, stage telemetry
  and STOP are checked. Four trace geometry checks passed (two modes in
  each precision build), with minimum gaps **0.172896 m** (Ideal) and
  **0.172833 m** (synthetic encoder mode).
- Cross-precision comparison: **4,375 cases passed**, peak absolute difference
  2.76993293e-06.
- JavaScript model/protocol suite and mocked dashboard suite passed. The
  dashboard suite includes live safety colors and extended stage decoding.
  Additional status tests passed **10 state/color cases and 7 label cases**.

The native simulator and host test runner now support Linux `cc` as well as
the existing Windows Visual Studio path. Old dashboard tests needed DOM mock
updates and alignment with existing pulse controls and synchronized telemetry.
Generated traces/build logs are not source files.

These are simulation and host tests, **not physical hardware validation**.
No board was flashed, no motors operated, and no ARM firmware build was run
(the cloud has no `arm-none-eabi-gcc`). STM32-selected host arithmetic is not
an on-target execution test. Windows execution was not rerun in this Linux
session. Course control still uses virtual yaw / encoder dead reckoning,
not cone sensing or physical chassis localization. Clearance is checked at
sampled modeled poses, not guaranteed under unmeasured slip, disturbances or
a different physical footprint. The repository's physical 1.5 kg payload
balance requirement remains a bench/rover validation task.

### Dashboard startup fix

The initial slalom commit omitted `course_status.js` from the HTTP server's
asset allowlist. Its 404 response prevented the dashboard module from loading,
leaving the canvas blank and buttons uninitialized. The server now serves it.
A new real-launcher test follows every local script import and verifies HTTP
200 and JavaScript MIME type. It reproduced the 404 before the fix; both HTTP
dashboard tests, the mocked JavaScript dashboard suite and the 17 status/label
cases passed afterward. Pull and restart the dashboard launcher; no firmware
rebuild or reflash is needed for this fix.

### Prominent current-stage display

A persistent **Current stage** banner above the main pendulum now shows the
live traversal stage in both modes (for example, `Stage 13/22 · Cone 2 · pass
on right`). Simulation shows final-hold elapsed time. Paused, stopped, faulted
and stale/missing telemetry have explicit labels; changing a setup selector
alone does not advance the displayed stage. The detailed telemetry remains
in the existing controls. This is dashboard-only and needs no board reflash.
The mocked dashboard suite checks banner placement, hardware stage decoding,
eight simulation stages and inactive/stale states; both real-launcher HTTP
tests and the 17 status/label cases also pass.

Stage changes now add a 3.5-second teal banner highlight, a **STAGE CHANGED**
cue and a large stage number. The first active stage uses **STAGE STARTED**.
Only stage identity triggers the cue; hold-counter updates do not retrigger
it. Stale/stopped states clear it, and reduced-motion preferences disable
color transitions. Cue timing/reset tests, mocked dashboard integration and
both real-launcher HTTP tests pass. No firmware changes or reflash required.

### December 1: reduce intermediate-stage settling delays

The uploaded November 30 unloaded-emulation trace reached final hold at 433.38 s.
Stage 14 alone lasted 66.39 s: position was within 0.05 m for 99.5% of its
samples and virtual lean within 1 degree for 100%, but heading was within the
old 0.1-degree band for only 2.1%. These are per-condition occupancy statistics,
not proof that heading alone caused every delay. Speed/rate checks also reset
settling. Motor hunting itself is not repaired by changing stage acceptance.

Intermediate stages 1–20 now enter the existing half-second settling dwell at
0.3 degree heading error and reset it above 0.5 degree. Any other failed
readiness check also resets dwell, requiring the entry band again. This avoids
repeated heading-boundary resets without skipping reference completion,
position/speed/lean/rate requirements, yaw/current saturation checks, or stage
timeout. Shared C supplies the tolerance to firmware and the PC simulator.
Stage 21 still requires 30 continuous seconds with the original 0.1-degree
heading tolerance. Neither final-hold behavior nor legacy course is relaxed.
No balance/yaw gains, motor tracking gains, PWM/current limits, watchdog or
STOP behavior changed.

Measured software comparisons (seconds include final hold):

| Nonlinear PC simulation | Baseline | Updated | Updated minimum footprint gap |
|---|---:|---:|---:|
| 0 degrees, 12 V | 533.71 | 486.60 | 0.170116 m |
| +1 degree, 11.1 V | 534.23 | 487.10 | 0.170118 m |
| -1 degree, 12 V | 534.23 | 487.09 | 0.170110 m |

Firmware host Ideal and synthetic-encoder runs complete at 493.25 / 492.99 s;
minimum sampled gaps are 0.167343 / 0.167290 m in both arithmetic profiles.
This reduces the nominal total time by about 9–10%, not to a four-minute course.
The 0.15 m minimum clearance and final pose assertions remain unchanged.

Validation commands:

```bash
python -m unittest discover -s pc-sim -p test_slalom.py -v
python -m unittest discover -s pc-sim -p 'test_*.py' -v
python hardware-demo/tests/run_host_tests.py
```

Full Python discovery passes 86 tests. The focused suite passes 7 tests,
including three full-course cases, entry/exit
heading ripple, reset by each of ten readiness guards, unchanged strict final
hold, timeout and geometry. The host runner passes all 12 configurations,
four sampled-path geometry checks and 4,375 precision comparisons (peak absolute
difference 2.76993293e-06). A pristine baseline snapshot passes its 4 original
slalom tests. An initial baseline run was interrupted by the source-fingerprint
guard when candidate edits changed shared source; the pristine rerun avoids
that contamination. No physical hardware run, Windows run or ARM firmware build
was performed. Hardware improvement remains unverified and requires rebuilding,
flashing and a fresh recorded run. The previous physical trace's final-hold
oscillation remains an open issue; do not claim this change fixes it.
