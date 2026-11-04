# Selectable STM32 feedback: software validation

Workspace: C:/Users/Aguir/Downloads/TEST_INVERTED_PENDULUM/controls_lab

Implemented:
- STM32 mode 3 integrates ideal nonlinear rover state; mode 4 uses real encoder
  position/velocity and a virtual pendulum driven by measured base acceleration.
- STM32 runs LQR and motor allocation; one physical channel uses D9/PC7 and D8/PA9.
- Dashboard selects feedback only while stopped and shows measured encoder state
  separately from ideal predictions. Old/pulse-only firmware cannot enable Run.
- shared/rover_config.h supplies both PC/STM32 controller profiles. Active
  max_force_N=0 disables the arbitrary 10 N cap; force bounds are calculated.
- Existing offline simulation and bounded 10% / 200 ms pulses remain available.

Completed checks:
- Four native C test executables: monitor lockout, enabled legacy/pulse paths,
  scope-only bounds/duration/Run rejection, new board feedback/dynamics/limits.
- New feedback test covers ideal recovery from 1 degree with stationary measured
  encoder, encoder authority with changing counts, active source-change rejection,
  freshness timeout, invalid disturbance, tilt stop, and derived force above 10 N.
- Dashboard mock-DOM/serial tests: both signed pulse packets; firmware capability
  gating; initial-angle command; ideal/measured display separation; source-switch
  interlock; missing board-state STOP; existing simulation actions/mode switching.
- Six Python tests passed against the compiled C controller and local HTTP server.
  This includes 5-degree recovery under the nominal PC model, a separate outward
  velocity tilt-stop case, shared-header change detection and failed-build lockout.
- ARM firmware builds passed for monitor, scope and controller profiles.
- Formatting checked with git diff --check.

Remaining validation:
- No oscilloscope measurement of physical timing or current/torque measurement.
- Powered encoder-feedback controller stability has not been validated.
- Hardware-button stop has not been exercised during this session.
- Reverse-pulse intermittency did not reproduce; its original cause remains unknown.

The controller profile is now flashed on the board. Generated build outputs stay
local in hardware-demo/build/controller and are not committed.

## Physical board checks — 2026-11-03

Controller build transferred through ST-LINK mass storage to NOD_G431RB.
Live COM3 configuration subsequently reported capabilities 3 (board-state and
controller enabled), confirming the new firmware is running. Motor supply was OFF.

Initial diagnostic reader encountered command-timeout faults. After changing the
host diagnostic from byte-at-a-time reads to buffered reads and clearing stale
input at open, the repeat completed without unexpected faults:
- Control sample interval: 10 ms throughout.
- Positive and negative 10% pulses: 20 active telemetry samples each; 19 nonzero
  samples when changing direction, consistent with one 10 ms reversal blank.
- Ideal 1-degree initial lean: approximately 0.034 degrees after 3 seconds.
- Encoder feedback at zero lean with stationary encoder: zero duty.
- Intentional command loss: timeout fault 1 and output returned to zero.
- Final STOP: disarmed, zero duty, no fault.

These are firmware telemetry observations, not oscilloscope measurements of pins
or powered controller validation. The initial host-reader failures do not establish
the cause of the previously reported intermittent reverse movement. Powered pulse results follow below. Hardware-button stop remains untested.

Powered pulse comparison (user confirmed 12 V / 1 A, secured motor):
- Single +10% pulse: +128 counts; single -10%: -140 counts.
- Three alternating pairs: +97/-140, +119/-150, +118/-151 counts.
- All eight pulses: 20 armed samples, 10 ms board sample interval, no faults.
  Direction changes had 19 nonzero-duty samples (one intentional blank interval).
- User observed the first forward/reverse pair move and stop normally.
- Final STOP after each session: zero duty, no fault, stationary encoder.

The intermittent reverse failure did not reproduce in this limited test. Unequal
counts do not establish the physical cause. No correction to motor firmware or
change to protective limits was made during these diagnostics.

User dashboard test:
After reconnecting through the dashboard, the user reported that the system was
working well. This is a user-observed functional result, not an instrumented
stability test; exact run settings and traces were not captured by the assistant.

## Subsequent local limit changes (not flashed)

Current ceiling remains 1.375 A per motor. Removed the separate 25% PWM
commissioning cap; the physical ceiling is 100% and the allocator derives duty
from modeled current, speed and supply. max_angle_rad=0 disables the fixed tilt
cutoff across shared control, board dynamics, PC plant and dashboard. Legacy
positive cutoff configurations remain supported. There is no replacement angle
threshold. Recovery must be evaluated from the trajectory, not absence of faults.

Validation: four host C executables and six PC simulation/server tests passed;
dashboard tests passed including >15-degree input, zero-limit configuration,
older-firmware cutoff enforcement and invalid input rejection. Controller ARM
build passed. Current tests cover both directions across wheel speeds and show
duty above 25% while modeled current remains bounded. PC tests accept +/-20 and
+/-90 degree starting states and integrate through the former 15-degree boundary;
this checks cutoff removal, not recovery at those angles. Nonfinite board state
still disarms, and explicitly configured legacy tilt cutoffs still work.

No flash, powered test, commit or push was performed for these limit changes.


## Existing-hardware normal stop

See MODEL_BASED_NORMAL_STOP.md for the subsequent local implementation and tests:
shared current-estimated slowdown, actual encoder speed for physical allocation in
Ideal mode, explicit immediate STOP, 3-second timeout, older firmware capability
gating. All four host C suites, ten Python tests and dashboard checks pass; all
three ARM profiles compile. No flash or physical run was performed.


## Automatic early intervention

Shared voltage-headroom guard added to PC and board. See
MODEL_BASED_NORMAL_STOP.md for derivation, replay numbers, timeout outcome and
remaining ~1.50 A predicted peak. Eleven Python tests, four host C suites and
dashboard tests pass. Controller build compiles. No flash or GitHub push.

## Early-slowdown firmware flashed — 2026-11-03

User confirmed motor supply OFF, ST-LINK USB connected and dashboard disconnected.
Controller profile built successfully and transferred to verified NOD_G431RB drive.
No ST-LINK FAIL.TXT reported. Binary SHA-256:
2CBD5BAD6B99A1D699650DF18E892BFC711AE320AB1D65514CC5F7D904ACACB9
COM3 verification reported capabilities 15 (including autonomous early slowdown).
201 stopped telemetry samples: dt 10 ms, zero duty, zero encoder delta, no faults.
Only STOP commands sent; no powered/controller run performed. Serial port released.
This supersedes earlier not-flashed statements for this controller revision.
No commit or GitHub push performed.


## Independent Ideal commands and failed balance — 2026-11-04

Fixed the coupling between the physical motor voltage and Ideal virtual dynamics.
The virtual controller allocates voltage using virtual speed; the physical
allocator takes that force request and real encoder speed separately. The board
adapter's reversal blanking no longer changes the Ideal plant voltage.

The shared horizontal boundary (+/-90 degrees) marks failed balancing, not ground
contact. The PC freezes at failure; STM32 modes freeze virtual state and enter
encoder-based normal slowdown. The failed-balance telemetry bit remains visible
after disarm. Normal slowdown always freezes board virtual state. Existing
timeouts, headroom intervention, emergency STOP and fault braking remain.

Validation completed: 12 Python simulation/server tests, four host C executables,
dashboard regression tests, controller/monitor/scope ARM builds, and git diff
--check. Host tests recover from both +5 and -5 degrees for 12 seconds with
stationary versus changing physical encoder traces, asserting identical Ideal
trajectories, different physical output and bounded modeled command current.
Both board feedback modes stop balancing at horizontal in both directions and
cannot resume through old in-flight heartbeat packets. PC failed state freezes
and requires Reset. The original no-feasible-force/current-spike regression is
retained with the new interventions explicitly bypassed only within that test.

New controller capabilities are 31. The last flashed revision still reports 15.
No flash, physical motor operation, commit or GitHub push was performed for this
fix. Host success does not establish physical motor stability or measured current
protection. Restart the dashboard launcher and refresh the page for PC changes;
using the corrected board logic requires a separate flash.


## PC continued fall and floor contact — 2026-11-04

PC Simulation now separates controller termination from physics animation.
After a controller fault, completed slowdown, or the horizontal failure boundary,
it continues with modeled zero-voltage MDD20A braking. The shutdown sample remains
available separately in the snapshot; subsequent readings describe the continuing
motion and are labeled post_control_brake_motion. Reset is required to rearm.
Pause still deliberately freezes the view. A slow PC reschedules pacing rather
than automatically pausing the experiment; viewer loss/source changes still pause.

Geometry: 1 m rod from matlab/model/rover_setup.m, user-specified 0.127 m pivot
height and 0.400 by 0.450 m footprint. Visualization assumes centered pivot and
0.450 m along travel. Floor contact is at acos(-0.127/1) = approximately 97.3
degrees. The tip impact is perfectly inelastic with horizontal momentum
preserved, followed by frictionless sliding contact and motor braking. No
chassis collision, bounce, compliance or rover tipping is modeled. Chassis
height/mount geometry are not inferred from footprint. This is an approximation,
not a claim to predict the actual impact.

PC regressions cover signed falls, nonpenetration, post-fault continued motion,
braking decay, retained shutdown sample, pause, reset and nominal recovery.
This change does not modify or flash STM32 firmware: board virtual-state freezing
and physical stop behavior remain as documented above.
