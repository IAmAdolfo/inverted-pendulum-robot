# Current regulation while retaining the MDD20A

Status: deferred hardware proposal. User subsequently ruled out adding a current
sensor. The active software-only approach is in MODEL_BASED_NORMAL_STOP.md.
The hardware described below is not installed or validated.
The user requires keeping the MDD20A. No replacement driver, PWM commissioning
cap, firmware flash, or purchase is authorized by this document.

## Requirement and limitation

Use the existing shared 5.5 A * 0.25 = 1.375 A per-motor value as the nominal
operating current bound. A nominal regulation threshold has sensing error,
latency and ripple; it is not a promise that instantaneous current never exceeds
1.375 A. Define allowable peak current/duration and a tolerance budget before
claiming a hard maximum. The manufacturer's 25%-of-stall guidance is not an
instantaneous damage threshold.

The MDD20A alone cannot enforce this target through PWM/DIR in all conditions.
PWM low brakes. There is no documented coast command, and its internal current
protection is at driver-scale current, not 1.375 A. A sensor plus firmware can
regulate normal drive and controlled slowing, but cannot guarantee the bound on
reset, watchdog timeout, emergency brake or mechanically driven overspeed.
Do not describe an ADC watchdog that forces PWM low as complete current protection.

## Measurement hardware proposal

Add bidirectional, PWM-tolerant INLINE winding-current sensing in one motor lead,
not solely in VB+ or VB-. Supply sensing misses current circulating during brake.
TI INA240 is a candidate amplifier family explicitly intended for this topology.
Use a properly laid-out assembled sensing board or reviewed PCB, not a bare IC
or unreviewed breadboard shunt in the high-current path.

Preliminary sizing example (not a wiring or shopping approval):
- INA240A1 gain 20 V/V, 10 milliohm Kelvin-connected shunt.
- 3.3 V amplifier supply, nominal 1.65 V bidirectional reference.
- Vout = 1.65 V + I * 0.20 V/A.
- +/-1.375 A produces approximately 1.925 V / 1.375 V.
- +/-6.96 A produces approximately 3.042 V / 0.258 V: check guaranteed
  amplifier/ADC headroom, reference accuracy and transient behavior on the actual board.
- At 5.5 A the shunt dissipates about 0.303 W. Select package, continuous and
  pulse ratings against the complete fault case, not just the operating target.

The exact board schematic, gain, shunt resistance, connector current ratings,
reference circuit, filtering, transient protection and ADC protection must be
verified before purchase/wiring. Preserve encoder PA0/PA1, PWM PC7/D9 and DIR
PA9/D8. Assign a free ADC-capable Nucleo pin only after checking the board pin map
and chosen sensor module. Never connect a motor terminal directly to an ADC.

## Firmware structure after sensor selection

1. Calibrate sensor offset with verified zero current. Establish signed scale and
   detect disconnected, out-of-range, saturated and stale samples. Sensor health
   must be explicit; a model estimate is not a fallback measurement.
2. Sample actual winding current using timer-triggered ADC synchronized to PWM,
   away from switching edges; select sampling delay from measured sensor settling.
3. Keep the 100 Hz pendulum controller as the outer loop. Convert requested torque
   to a signed current reference bounded by the existing shared current setting.
4. Add a faster measured-current loop with anti-windup, voltage feedforward and
   physical voltage saturation. Determine rate and gains from motor electrical
   dynamics/sensor response; do not invent gains from the old LQR loop.
5. Use real encoder speed for physical output checks even when the displayed
   virtual state uses ideal feedback. Predicted rover speed is not motor speed.
6. Implement normal stopping as controlled deceleration while the sensing/loop
   remains healthy, then brake near rest. Do not silently continue driving after
   an emergency STOP or communications fault; those remain explicit brake faults.
7. Dashboard reports measured current, reference current, sampled peaks and sensor
   validity separately from model predictions. Tests cover polarity, reversal,
   saturation, timeout, sensor failure and reset, followed by instrumented bench validation.

## What a hard all-state current restriction would additionally require

Keeping the MDD20A may require an independently engineered motor-side protection/
isolation stage capable of interrupting bidirectional current and managing winding
energy and transients. Cutting only the supply or forcing PWM low must not be
assumed to stop braking current. A plain relay/MOSFET/fuse is not a complete design
or precision 1.375 A regulator. This needs electrical design and validation before
implementation; no such stage has been selected or built here.

## Next action

Select and obtain/review an inline current-sensing board. The lab currently has
only an N2843A voltage probe and supply display. Those do not establish winding
current during braking. Once the sensor schematic/part is known, finish the ADC
pin assignment and implement measurement-first firmware before enabling the
current loop. Until then the existing firmware is still model-limited, not
measured-current regulated. No runtime firmware changes were made for this proposal.

## Primary references

- Cytron MDD20A datasheet, Table 3 and section 5:
  https://cdn.robotshop.com/media/c/cyt/rb-cyt-287/pdf/cytron-20a-6v-30v-dual-dc-motor-driver-datasheet.pdf
- TI INA240 data sheet (gain options, supplies, references, inline sensing):
  https://www.ti.com/lit/ds/symlink/ina240.pdf
- TI inline motor-current sensing application brief:
  https://training-dev.ti.com/document-viewer/lit/html/sboa160
- Pololu motor 4752 specifications and operating guidance:
  https://www.pololu.com/product/4752
