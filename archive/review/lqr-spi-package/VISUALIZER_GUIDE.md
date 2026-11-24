# Rover balance lab

The interactive view in the conversation simulates your repository's nominal
straight-line plant and the same force-to-voltage conversion used by this
package. It is not connected to your STM32 and does not replay sensor readings.

## Use it

1. Select **1° lean / 25% duty / 10 N**, then Play. The rover moves under the
   pendulum, corrects the lean, and returns near its starting position.
2. Select **5° lean / 25% duty / 10 N**. The available force is insufficient;
   the simulation stops at 15° after approximately 1.46562 seconds.
3. Select **5° lean / larger model envelope** to compare a successful modeled
   recovery. This case permits 100% duty and a 100 N force cap, but retains the
   1.375 A predicted per-motor current cap. The current/voltage constraints can
   therefore limit available force far below 100 N. These are comparison
   settings, not approved hardware operating limits.
4. Open **Controller gains & actuator limits** and paste your selected K values.
   Keep the state order [position, velocity, lean, lean rate] and the same units
   and signs. Press Apply & rewind. Changing fields does not take effect until
   you press Apply. The visualizer does not design a new K for you.
5. Use slow motion, the time slider, or select a point in either chart to
   inspect the run. Replay starts a finite run from time zero; nothing loops.

## What is displayed

- Wheel spokes rotate according to modeled travel / 0.0485 m radius.
- The tip follows a 1 m rod; the model's center of mass is at 0.875 m.
- Body and axle drawings are schematic; chassis dimensions are not measured.
- Position and lean use actual numerical states. The camera/scale is fixed
  within each run and chosen to contain the computed travel.
- Requested force is the LQR output. The force arrow shows motor-model force
  under the held voltage. The arrow length is a bounded visual cue, not an axis.
- Signed PWM is the held voltage divided by battery voltage. Its sign is the
  abstract forward motor-voltage direction, before physical DIR mounting signs.
- Encoder counts are rounded from modeled travel using 1920 counts/revolution.
  They are explanatory readings, not quantized feedback to the controller.
- The status line describes the computed outcome of the whole run, including
  while playback is paused near its beginning.

## Equations and numerical method

Default gains match the package's nominal MATLAB design:

`K = [-50, -65.36449527, -448.5639414, -130.5907094]`

The controller uses `F = -K*x` with zero reference. It applies the same feasible
force interval and voltage calculation as `firmware/rover_control.c` and
`matlab/force_to_pwm.m`. Equal left/right speed and equal load sharing are
assumed for the four motors.

The plant uses M=5 kg, m=2 kg, L=0.875 m, J=5/3 kg m², g=9.81 m/s². These are
the repository's nominal values, not measurements of your finished rover.
Motor constants and the wheel diameter match `demo-output/rover_parameters.h`.

Voltage is held for one control period (default 10 ms). During that interval,
current is recomputed from `(V - Ke*v/r)/R` and force from
`4*(Kt*I - b*v/r)/r`. Nonlinear mechanics match `rover_plant.m`.
Integration uses RK4 with steps no larger than 0.5 ms and locates the 15° stop
within the final step. Playback interpolates states between stored control
samples; it does not change the simulation step or control rate.

Current bounds are predictions at command instants, not a physical current
regulator. The simulator reports a between-update exceedance rather than
silently clipping physical current. The 8-second run also stops on an infeasible
command or invalid numerical state.

## Validation and scope

All five preset-equivalent numerical cases were compared with MATLAB's
voltage-hold output. Final-state absolute differences were below 1e-8 in their
respective units. Play/pause, scrubbing, preset changes, zero gains, invalid
inputs and 320-pixel layout were checked in a browser. Read
`visualizer-test-results.json`. Charts use pinned D3 7.9.0; the local preview
used a downloaded copy because its browser could not access the network.
The conversation view loads the approved CDN. If unavailable, motion and
numeric readings continue without the plots.

The model uses ideal state feedback. It does not simulate SPI communication,
the complementary filter, mounting errors, encoder quantization in feedback,
sampling jitter, motor inductance, slip, backlash, driver deadtime, unequal
motor loads or battery regeneration. Successful animation is not proof that
the physical rover will balance. Bring measured parameters, sensing delays and
motor response into the MATLAB model before selecting deployment gains.
