# Failed simulation and MDD20A stop/current behavior

## Evidence from the supplied telemetry

Input: rover-simulation.csv (55 dashboard samples; original file unchanged).
Initial state: +15 degrees, zero speed. Logged voltage at full duty implies 12 V.
First logged +100% duty: 0.34 s, with lean already reduced to 9.525 degrees.
This early voltage saturation does not by itself identify a unique tuning cause.
Last logged healthy row: 2.65 s, -12 V, -2.17316 m/s, predicted current 1.37199 A.
Fault row: 2.66 s, -2.20117 m/s, -118.511 degrees, status 5 (no feasible force).
The CSV sampled more slowly than the 100 Hz controller, so intermediate samples
and current maxima cannot be inferred solely from the exported rows.

Replaying the current local controller/plant at +15 degrees and 12 V reproduces
this fault at 2.66 s. At that state, output-shaft speed is about -45.385 rad/s and
back EMF is -15.187 V. With R=2.181818 ohm:
- Last held -12 V gives approximately +1.46057 A, already above 1.375 A.
- Zero terminal voltage gives approximately +6.96057 A of modeled braking current.
- To keep |I| <= 1.375 A, terminal voltage would need to lie approximately in
  [-18.187, -12.187] V. This has no overlap with the available [-12, +12] V.

The old server replaced its last applied command with zero on a fault and then
recomputed the frozen state's current and force. That produced the 6.96 A and
148.7 N display without integrating a braking trajectory. It was not measured
hardware current or an inductive transient. The current controller bounds its
command at the start of each sample; the held voltage and changing speed allow
current to depart from that bound before the next sample.

## Verified driver behavior

Cytron MDD20A datasheet Rev 1.0, Table 3: PWM LOW gives both outputs LOW (Brake),
regardless of DIR. The PWM/DIR truth table has no coast state. Thus existing STOP,
fault shutdown and direction-change blanking are braking requests. They must not
be described as an open circuit or guaranteed zero motor current. Software must
not continue driving after STOP to try to cancel back EMF.

The driver's own temperature-dependent overcurrent protection protects a driver
rated 20 A continuous / 60 A peak per channel. It does not establish a 1.375 A
motor-current limit. Do not treat the bench supply's input current display/limit
as winding current during PWM or braking.

Manufacturer product page (links its datasheet):
https://my.cytron.io/c-motor-driver/c-dc-motor-driver/p-20amp-6v-30v-dc-motor-driver-2-channels
Cytron-authored datasheet mirror, Table 3 and section 5:
https://cdn.robotshop.com/media/c/cyt/rb-cyt-287/pdf/cytron-20a-6v-30v-dual-dc-motor-driver-datasheet.pdf

## Local changes

- Keep the last applied simulated interval intact when allocation fails; latch
  the fault and freeze state until Reset. Do not mix a zero-voltage preview with
  the previous integrated trajectory.
- Show command-current estimate, predicted end-of-interval current, sampled
  integration peak, separate zero-PWM brake estimate, and measured-current
  availability. Hardware measured current remains unavailable (no sensor).
- Latch a diagnostic when the predicted integration peak exceeds the existing
  shared current limit; do not silently clip the plant or add another limit.
- Label fault-braking predictions explicitly as estimates at a frozen state.
- Extend CSV with diagnostic quantities and retain a fault transition even if it
  arrives at the same simulation time as the previous dashboard sample.
- Document the firmware's existing zero-PWM brake behavior. No unsupported coast
  command or unverified current-control loop was added.

Model limitations: algebraic I=(V-ke*w)/R with average PWM voltage; no inductance,
PWM ripple, switching losses, driver thermal/current chopping, gear friction
transients, bus regeneration dynamics or current sensor. The brake estimate is
useful for identifying risk, not predicting exact transient current or damage.
Simulation PAUSE freezes time; it does not simulate a powered hardware stop.

## Validation and next hardware step

Eight Python simulation/server tests and the dashboard tests pass. Regressions
reproduce the supplied failure, separate ~1.46 A last-sample prediction from
~6.96 A brake prediction, preserve fault latch/reset behavior, verify brake-current
signs and distinguish missing current measurements. No board was flashed, motor
command sent, or GitHub push performed for this work.

Before expanded powered tests, identify a suitable DC-capable current probe or
current-sensing arrangement and verify the actual motor winding current through
bounded pulses, reversal and braking. The N2843A is a voltage probe, not a current
probe. Scope/shunt wiring must be designed for the floating H-bridge outputs;
do not improvise a grounded probe connection across motor outputs.

A guaranteed 1.375 A hardware limit still requires a suitable current-regulated
power stage or engineered sensing/control/protection including braking behavior.
This cannot be supplied merely by a dashboard change or by flashing these files.

Input SHA-256: 2d5fa3dd4bee28e74c161c754439a00b03ddfd46f792967c9138f8c5f4d121cf
