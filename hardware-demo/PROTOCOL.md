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

Command flags: 0 STOP, 1 legacy PC-pendulum controller, 2 bounded jog, 3 board ideal feedback, 4 board encoder feedback. Float values: virtual theta radians, virtual omega rad/s, entered supply V, target position meters, signed jog duty, virtual pendulum disturbance N, then four zeros. For modes 3/4 the initial theta is latched on arming, position reference is the encoder origin at arming, and the board integrates theta/omega itself. PC position/velocity are never used as feedback. Commands cannot switch active modes without STOP. Position and velocity feedback are never accepted from the PC. Command sequence/time echo a received telemetry frame, not a PC clock. STOP is accepted regardless of age. Active commands require increasing echoed sequence, no more than five frames behind, and board age ≤60 ms. A repeated command cannot refresh the watchdog. A STOP handshake is mandatory before initial arming and after any fault; active commands alone cannot rearm. Jog ends after 200 ms regardless of continuing commands.

Telemetry is nominally 100 Hz. Float values: encoder position m, filtered encoder velocity m/s, requested force N, limited force N, actual signed PWM duty (including direction-change blanking), modeled per-motor current A, entered supply V, counts/output-shaft revolution, wheel radius m, measured control dt seconds. Flags: bit 0 armed, bit 1 firmware permits motors, bit 2 allocator saturated, bit 3 jogging, bits 8+ fault code. Raw count is the TIM2 snapshot, unsigned and wrapping.

Configuration is sent every 100 control samples. Float values: K[0..3], max duty, max force N, max angle rad, control sample seconds, modeled current cap A, modeled total motor count. Type-3 flags: bit 0 supports board feedback/state; bit 1 controller modes are permitted (not scope-only or monitor-only). The count field advertises jog duty in basis points. Configuration cannot be written from the browser. A zero max-force field means no extra force cap; available force is derived by the allocator.

Faults: 1 stale command; 2 timing; 3 encoder; 4 invalid command; 7 output compile-locked; 8 UART; 9 physical button latched; 11–15 are 10 + RoverStatus (bad config/sample/timing/tilt/no feasible force). A browser STOP clears software faults but the board button latch remains until reset. A validity/CRC failure is discarded; absence of fresh valid state then triggers the timeout. State after a corrupt encoder delta is discarded without inventing travel.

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
Ideal mode integrates the nominal four-motor rover plant driven by the previous
applied voltage. Encoder mode prescribes base acceleration from filtered encoder
velocity. Both apply LQR output to the one physical motor on D9/D8.
Ideal mode is open-loop with respect to physical motion; prediction is not proof
of actual motor speed, current, torque, or position. Modeled current is not
measured current protection. Both retain encoder plausibility checks, command
freshness timeout, STOP handshake, tilt cutoff, PWM bound and hardware watchdog.

A scope build accepts only jog and STOP. A monitor build cannot energize outputs.
Mode changes require STOP and explicit re-arming. Settings edits on the PC do not
change an already flashed board.
