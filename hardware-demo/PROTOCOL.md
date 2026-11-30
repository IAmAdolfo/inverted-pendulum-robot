# Encoder demo protocol v1

LPUART1/ST-LINK VCP, 230400 baud, 8N1. Frames are 64 bytes, little endian. UART RX uses an interrupt-fed 256-byte ring while the foreground loop controls motors and transmits telemetry. The browser keeps at most one outgoing packet in flight plus one newest pending state.

| Offset | Field |
|---|---|
| 0–1 | ASCII `RV` |
| 2 | version 1 |
| 3 | type: 1 command, 2 telemetry, 3 configuration, 4 board state |
| 4 | uint32 sequence |
| 8 | uint32 board timestamp, ms |
| 12 | uint32 flags |
| 16 | uint32 raw encoder counter (type 2); jog basis points (type 3) |
| 20–59 | ten IEEE754 float32 values |
| 60–61 | zero, reserved |
| 62–63 | CRC16-CCITT-FALSE of bytes 0–61: poly 0x1021, initial 0xffff, no reflection/xorout |

Command flags: 0 STOP, 1 legacy PC-pendulum controller, 2 bounded jog, 3 board ideal feedback, 4 board encoder feedback, 5 normal slowdown (only from an active controller mode). Float values: virtual theta radians, virtual omega rad/s, entered supply V, target position meters, signed jog duty, virtual pendulum disturbance N, then four zeros. For modes 3/4 the initial theta is latched on arming, position reference is the encoder origin at arming, and the board integrates theta/omega itself. PC position/velocity are never used as feedback. Commands cannot switch active modes without STOP. Position and velocity feedback are never accepted from the PC. Command sequence/time echo a received telemetry frame, not a PC clock. STOP is accepted regardless of age. Active commands require increasing echoed sequence, no more than five frames behind, and board age ≤60 ms. A repeated command cannot refresh the watchdog. A STOP handshake is mandatory before initial arming and after any fault; active commands alone cannot rearm. Jog ends after 200 ms regardless of continuing commands.

Telemetry is nominally 100 Hz. Float values: encoder position m, filtered encoder velocity m/s, requested force N, limited force N, actual signed PWM duty (including direction-change blanking), modeled per-motor current A, entered supply V, counts/output-shaft revolution, wheel radius m, measured control dt seconds. Flags: bit 0 armed, bit 1 firmware permits motors, bit 2 allocator saturated, bit 3 jogging, bit 4 automatic slowdown occurred (retained until next arm), bit 5 failed balance (retained until next arm), bits 8+ fault code. Raw count is the TIM2 snapshot, unsigned and wrapping.

Configuration is sent every 100 control samples. Float values: K[0..3], max duty, max force N, max angle rad, control sample seconds, modeled current cap A, modeled total motor count. Type-3 flags: bit 0 supports board feedback/state; bit 1 controller modes are permitted (not scope-only or monitor-only); bit 2 supports normal slowdown and encoder-based physical allocation in every controller mode; bit 3 supports autonomous voltage-headroom slowdown; bit 4 supports independent Ideal plant allocation and the horizontal failed-balance boundary. The count field advertises jog duty in basis points. Configuration cannot be written from the browser. A zero max-force field means no extra force cap; available force is derived by the allocator. A zero max-angle field disables the optional tilt cutoff, not the horizontal failed-balance boundary; positive values retain the optional cutoff. Nonfinite states are always rejected. Refresh the dashboard for zero-angle-limit support.

Faults: 1 stale command; 2 timing; 3 encoder; 4 invalid command; 7 output compile-locked; 8 UART; 9 physical button latched; 11–16 are 10 + RoverStatus (bad config/sample/timing/tilt/no feasible force/normal stop timeout). A browser STOP clears software faults but the board button latch remains until reset. A validity/CRC failure is discarded; absence of fresh valid state then triggers the timeout. State after a corrupt encoder delta is discarded without inventing travel.

The controller runs in the foreground on a 10 ms board-tick schedule. UART receive is interrupt-driven, TIM2 counts independently, and TIM3 generates PWM independently. Actual sample intervals outside 8–12 ms disarm. UART transmit is bounded to 5 ms per frame. Direction reversal immediately zeros PWM, changes DIR, and leaves one control interval blank. The watchdog covers a stalled main loop. None of these timings have yet been measured on the user's physical board.

## Board state (type 4)

Sent immediately before each matching type-2 packet, with identical sequence and
timestamp. Flags contain active mode, count is the raw encoder snapshot. Floats:
virtual theta rad, virtual omega rad/s, base acceleration m/s2, selected travel m
relative to run origin, selected velocity m/s, modeled per-motor shaft torque Nm,
requested signed left duty, feasible minimum force N, feasible maximum force N,
model time s. Type-2 position/velocity always remain measured encoder values.
Missing or mismatched type-4 state during a new controller run stops the browser;
no fallback from encoder to ideal state is permitted.

Modes 3 and 4 integrate the virtual pendulum on the STM32 at each control tick.
Ideal mode integrates the nominal four-motor rover plant driven by its own previous
model voltage, allocated using virtual wheel speed. Its requested limited force is
separately allocated to physical PWM using real encoder speed. Encoder mode prescribes base acceleration from filtered encoder
velocity. Both apply LQR output to the one physical motor on D9/D8.
Ideal mode is open-loop with respect to physical motion; prediction is not proof
of actual motor speed, current, torque, or position. Modeled current is not
measured current protection. Both retain encoder plausibility checks, command
freshness timeout, STOP handshake, PWM bound and hardware watchdog. The optional
tilt cutoff is disabled in the current shared profile; it does not determine
whether a run recovered. Numerical state failures still disarm.

A scope build accepts only jog and STOP. A monitor build cannot energize outputs.
Mode changes require STOP and explicit re-arming. Settings edits on the PC do not
change an already flashed board.

## Physical output meaning

The present MDD20A PWM/DIR interface commands BRAKE at zero PWM (datasheet Table
3). STOP, faults and reversal blanking use this state, not coast. Type-2 current
is the controller's modeled command estimate, not measured winding current and
not an estimate of braking current after disarm. Its zero value on a stop does
not prove zero physical current. There is no current sensor in this firmware.

## Normal slowdown (command mode 5)

A fresh mode-5 request can transition only from modes 1, 3 or 4; it cannot arm an
idle board or extend a jog. Repeated mode-5 packets refresh command freshness but
never restart the slowdown deadline. STOP mode 0 still overrides immediately.
State packets report mode 5 while slowing. Balancing is disengaged and virtual
state freezes while the physical motor slows. The output allocator uses the unfiltered, most recent
encoder-interval speed in every controller mode, including Ideal. The filtered
speed remains available for virtual-state feedback and display. The single wired
motor's measured speed is used for both sides of the symmetric allocator.

The shared normal-stop helper requests opposing modeled current within the same
1.375 A bound, with voltage feasibility checks. It transitions to zero-PWM brake
after 100 ms near encoder-resolution standstill and within the modeled brake
current bound. It faults after a 3 s deadline (fault 16); stale commands, bad
encoder data, infeasible force and emergency STOP retain immediate braking.
These timings are shared experiment settings, not new current or duty limits.
The existing 10% bounded jog is still a direct diagnostic pulse, not this controller.

Automatic headroom intervention can switch an active controller to mode 5 without
waiting for a PC request. Type-2 bit 4 reports the event; paired type-4 mode 5
reports ongoing slowdown. The client follows with mode-5 heartbeat commands.
In-flight heartbeats of the original mode remain accepted only during an automatic
slowdown and cannot restore balancing/reset the deadline. STOP remains immediate.
The common trigger is |ke*w| + R*I_limit >= battery*max_duty using actual encoder
speed. It reserves voltage headroom; it does not guarantee hardware current.

## Failed balancing experiment

The shared ROVER_BALANCE_FAILED_RAD is +/-90 degrees from upright. On reaching
horizontal, modes 3/4 freeze the virtual state and enter normal slowdown with
telemetry bits 4 and 5 set. Mode 1 also stops balancing at this boundary. The
physical slowdown still uses live encoder data and retains timeout/fault braking.
This boundary marks experiment failure; it is not ground-contact physics or a
restored 15-degree cutoff. A fresh arm must start strictly inside the boundary.
Controller capability flags are now 31; earlier firmware reports 15.

### Three-cone course extension

Configuration capability bit `8192` permits command `v[6]=4` (full course plus
three-cone slalom). Existing `v[6]=3` retains the legacy course. Mode 4 here is
a trajectory selection, not the command feedback-mode flag. Slalom supports
feedback flags 3 (Ideal) and 7 (Unloaded Motor, requiring dual feedback);
feedback flag 4 (Encoder) rejects it. Arm parameters must still remain unchanged
throughout the run, and all existing command freshness/STOP checks apply.

Type 7 course telemetry stores the complete stage in `flags >> 16`; bits 0–3
retain the low stage nibble for older decoders. Bits 4 and 5 still mean dual
feedback and yaw limited. This avoids aliasing stage 16+ with those flags.
Type 5 `count` continues to carry the full stage. Stage 21 is the continuous
30-second final balance; 22 means completed while balancing remains enabled.
See [the course guide](../docs/THREE_CONE_SLALOM.md) for geometry and stage meanings.
