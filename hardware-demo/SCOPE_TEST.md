# D9 / D8 oscilloscope test

Target: NUCLEO-G431RB (STM32G431RB). Keep the MDD20A motor supply disconnected.

The scope build is in `build/scope/encoder_demo.elf` and `.bin`, configured with
`-DDEMO_SCOPE_TEST=ON`. It enables only the existing +/-3% duty, 200 ms jog
commands. Controller Run is rejected. Normal builds keep motor output disabled
by default. Flashing normal firmware later replaces this test image.

- D9 / PC7: TIM3 channel 2, AF2, 20 kHz PWM.
- D8 / PA9: direction output.
- Scope ground clip: Nucleo GND only. Do not attach it to M1A or M1B.
- Scope tip: D9. Expected commanded waveform during a pulse: approximately
  0–3.3 V, 50 us period and 1.5 us high time. Output is low between commands.

Open the root OPEN_ROVER_DASHBOARD.cmd, select Hardware and connect COM3.
With motor power disconnected, confirm the commissioning checkbox and use a
single +3% pulse. Use single-shot rising-edge triggering to capture the burst.
The -3% pulse changes D8 direction; a control interval is blanked on reversal.
Do not use Run controller for this test.

The scope image was copied to the NOD_G431RB ST-LINK programming drive; no
FAIL.TXT was reported. Reading COM3 at 230400 baud subsequently produced 386
CRC-valid packets, with flags=2 (output permitted but inactive), no fault,
and applied PWM=0. No pulse command or motor operation was performed by the
assistant, and electrical waveforms have not yet been measured.
