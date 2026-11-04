# Existing-hardware current estimation and normal stopping

Implemented locally; no sensor added, no flash, no powered test, no GitHub push.
MDD20A, NUCLEO-G431RB and existing channel-1 wiring are retained.

## Dashboard controls

- Slow & stop: leave balancing mode, request modeled-current-limited deceleration,
  then finish with zero-PWM braking near standstill. The virtual pendulum may fall
  during this operation; the objective is slowing the motor, not balancing.
- STOP / PAUSE: immediate stop command on hardware; immediate time freeze in PC
  simulation. Never waits for normal deceleration.
- Disconnect, hidden page, stale telemetry, physical stop button and faults retain
  their immediate stop behavior. A normal stop is not an emergency stop.

The Slow & stop button is disabled for older firmware, monitor-only and scope-only
builds. New controller firmware advertises capability bit 2. Stop before changing
feedback or restarting. Repeated slowdown requests cannot prolong the 3 s deadline.

## Shared calculations

Both PC and board call shared/rover_stop.h with the same config and timing settings.
PC uses simulated wheel speed; board uses actual encoder-interval speed for
physical allocation, even while Ideal state supplies the LQR force request.
The filtered encoder speed still supplies displayed/virtual state. Ideal state
remains a model, but physical voltage depends on measured motor speed, so its
trajectory need not exactly reproduce the isolated PC simulation.

At each sample, target current opposes rotation. At low speed it matches the
zero-terminal-voltage brake estimate; at higher speed its magnitude is bounded
by the shared modeled current limit. The allocator also checks available supply
voltage and back EMF. There is no added 25% PWM ceiling. Current target remains
5.5 A * 0.25 = 1.375 A per motor; PWM has its physical 100% ceiling.

Near-rest resolution is derived from two encoder counts per control sample.
Completion also requires modeled zero-voltage brake current within the current
bound and 100 ms consecutive settling. Deadline is 3 s. These are experiment
settings in shared/rover_config.h, not duplicate current settings. Timeout or
infeasible voltage faults rather than pretending the current can be constrained.

## Limitations

This remains sample-based estimation using nominal motor constants, entered
supply voltage and encoder speed. It is not measured-current regulation. Encoder
quantization, parameter errors, between-sample changes, actual supply variation,
PWM ripple, braking and direction blanking can violate the modeled bound.
Immediate STOP still requests MDD20A brake, not coast; this patch cannot guarantee
1.375 A during a fault. Existing bounded jog pulses remain direct duty diagnostics.
No motor measurement or sensor is fabricated in the UI or telemetry.

## Validation

- Four host C executables pass, including raw encoder / ideal-speed disagreement,
  correct physical current calculation, normal-stop completion and timeout,
  idle-arm rejection, freshness, immediate-stop priority and infeasible back EMF.
- Ten Python simulation/server tests pass, including shared-stop signed currents,
  completion, timeout, fault handling, ordinary-stop API and immediate pause.
- Dashboard tests pass, including new button capability gating and STOP override.
- Controller, monitor and scope ARM builds compile.
- Additional PC trajectories: after 0.2 s at +/-1 degree, initial speed magnitude
  0.09587 m/s fell to 0.00723 m/s in 0.20 s of normal stopping; after a 5-degree
  start, 0.49564 m/s fell to 0.00076 m/s in 0.32 s. Both completed without faults.
  These are virtual plant results, not measurements of the unloaded motor.

To load the PC update, close the launcher terminal and reopen
OPEN_ROVER_DASHBOARD.cmd, then refresh the page. The physical board requires a
separate deliberate flash; a PC rebuild does not update it.

## Automatic voltage-headroom intervention

The shared rover_needs_early_stop helper now runs before regular controller output.
It triggers when either motor's |ke * wheel_speed| + R * current_limit reaches
available voltage (battery * physical duty ceiling). R * current_limit reserves
voltage corresponding to full modeled current. This is a conservative intervention
policy, not the mathematical no-feasible-force boundary, which occurs later at
|back_EMF| > available_voltage + R * current_limit. No independent PWM/angle cap
or fixed speed number was added; the trigger changes with voltage and motor data.

At the current 12 V settings the reserve is 3 V, so intervention starts around
9 V back EMF, 26.90 rad/s shaft speed, or 1.3045 m/s equivalent wheel travel speed.
Sampling means the observed trigger may be later. PC uses simulated speed; board
uses the most recent raw encoder-interval speed, including in Ideal feedback.

Intervention latches normal-stop mode and disengages balancing. The board accepts
in-flight original-mode heartbeats without returning to balancing or resetting
the deadline. Freshness, physical STOP, immediate software STOP, bad samples and
voltage infeasibility retain their existing precedence. There is no automatic
restart. On the PC, Reset is required after automatic intervention. CSV gains an
automatic_slowdown column. The dashboard reports the autonomous transition.

### Historical replay before the horizontal failure boundary

Original baseline (new guard explicitly bypassed in a regression only):
no-feasible-force at 2.66 s, speed -2.20117 m/s, zero-PWM brake estimate 6.96057 A.
Production has no UI switch to bypass the guard.

Guarded run: intervention at 0.33 s, speed +1.33603 m/s. It reaches the 3 s normal
stop deadline at simulation time 3.33 s, with speed about -0.0027 m/s and brake
estimate about +0.0084 A. It reports timeout fault 6, not successful settling:
the virtual pendulum keeps disturbing the plant and prevents the required
consecutive near-rest interval. This is a reduced-braking-current outcome for
this replay, not a recovered pendulum or a fully successful normal stop.

The predicted within-run current peak is about 1.5047 A; the command's model
constraint still does not bound between-sample current. The software does not
hide this violation. Symmetric -15 degree replay has the opposite signs and same
outcome. +/-5 degree and +1 degree nominal 12-second checks do not trigger the
intervention. Additional +20 and +35 degree examples stop without timeout, but
that is not evidence of balance recovery at those angles.

Validation: four C host executables, eleven Python simulation/server tests and
dashboard regressions pass. Tests include both signs, supply dependence, actual
versus ideal speed, original-command heartbeat races, immediate STOP priority,
CSV event markers, baseline failure and guarded timeout/low-brake-current result.
No physical current verification, flash or motor operation was performed.

## Independent Ideal plant and failed balance

The current board source gives the ideal plant its own voltage command, derived
from virtual speed. Physical PWM is separately allocated from that force request
and actual encoder speed. Physical guards can end a run but no longer distort
the ideal dynamics through their voltage command.

At +/-90 degrees, PC simulation freezes the failed experiment. The board freezes
virtual state and attempts encoder-based normal slowdown, retaining immediate
fault braking and the existing deadline. All board normal slowdowns now freeze
virtual state. Historical replay times/peaks above predate this boundary. Neither
a frozen display nor a modeled current estimate proves physical standstill or
measured current protection. The 15-degree cutoff remains disabled.
