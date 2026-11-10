# Single-motor speed demonstration

This profile controls the measured speed of one Pololu 4752 gearbox output shaft. It does not balance a rover or virtual pendulum. Existing controller and bench profiles remain separate.

Build: `hardware-demo/build.ps1 -Profile speed`. Image: `hardware-demo/build/speed/encoder_demo.elf`. Program and verify with MDD20A motor power physically disconnected.

Launch the page using `py hardware-demo/speed_server.py`; open the URL in `hardware-demo/build/speed-url.txt` with desktop Chrome or Edge. Disconnect the old dashboard's serial connection before connecting this page. The page requires the dedicated speed-firmware capability and will not arm other profiles. Old dashboard Run commands are rejected by this firmware.

## Initial demonstration settings

- Forward-only target: 0–60 output-shaft RPM, default 20 RPM.
- Target ramp: 20 RPM/s; PWM changes at no more than 25 percentage points/s in normal control.
- PWM ceiling: 25%; maximum run: 15 seconds, then STOP and a fresh user Run are required.
- PI: Kp 0.002 duty/RPM; Ki 0.003 duty/(RPM·s), conditional integration including slew limits.
- Feedforward uses the existing motor back-EMF constant and nominal 12 V command setting. Use a 12 V supply for the initial supervised test; this voltage is not measured.
- Encoder scaling: 1920 counts per gearbox output revolution. Verify this independently; incorrect scaling changes actual speed limits.
- Stops: 60 ms command freshness timeout, immediate STOP, encoder speed above 100 RPM, sustained reverse counts, and stalled/missing encoder response. These supplement the board watchdog and blue-button stop.
- Zero PWM is brake, not coast. There is no measured current limiting. Never increase limits to overcome an unexplained stall fault.

## Before any powered run

Keep motor power disconnected while connecting USB and checking this page. Reset the board if it was halted after programming. Check live encoder telemetry and direction; do not force a gearbox that resists turning. Secure the motor and keep shaft/couplings clear. The supervisor must verify the encoder wiring/scaling/direction, suitable independent supply current limit, and physical power disconnect before enabling motor power.

For the first supervised run, leave target at 20 RPM and keep the cutoff accessible. Click Run explicitly. Stop immediately for unexpected direction, oscillation, noise or current. Record the CSV before any tuning. A zero target ramps down without reversing drive; STOP cuts PWM immediately. Changing target during a run does not extend the 15-second limit.

## Verification and limits of the result

Host tests exercise profile isolation, bounds, watchdog freshness, stall/reverse/overspeed faults, STOP, zero target, anti-windup and quantized synthetic motor tracking at several response gains/time constants. Browser-state tests exercise explicit arming, capability checks, packet freshness, faults and reset handling.

Passing these offline checks and flash verification does not establish physical tracking, motor current or stable operation under load. Gains are provisional pending a supervised recording. No powered motor run is performed by the automated setup.

Protocol: command type 1/mode 6, v[3]=target RPM; all balancing and jog modes rejected by this build. Config type 3 flag 128 identifies this profile. Type 2 retains encoder travel/speed, applied duty and fault codes; force/current slots are zero and must not be interpreted as measured current. Type 4 reports target RPM, ramped RPM, measured RPM, integrator duty and elapsed run seconds in v[0..4]. The speed CSV labels RPM/PWM and faults directly.
