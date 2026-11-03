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
