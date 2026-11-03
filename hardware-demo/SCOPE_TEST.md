# D9 / D8 oscilloscope test

Target: NUCLEO-G431RB (STM32G431RB). Keep the MDD20A motor supply disconnected.

The scope build is in `build/scope/encoder_demo.elf` and `.bin`, configured with
`-DDEMO_SCOPE_TEST=ON`. It enables only the existing +/-10% duty, 200 ms jog
commands. Controller Run is rejected. Normal builds keep motor output disabled
by default. Flashing normal firmware later replaces this test image.

- D9 / PC7: TIM3 channel 2, AF2, 20 kHz PWM.
- D8 / PA9: direction output.
- Scope ground clip: Nucleo GND only. Do not attach it to M1A or M1B.
- Scope tip: D9. Expected commanded waveform during a pulse: approximately
  0–3.3 V, 50 us period and 5 us high time. Output is low between commands.

Open the root OPEN_ROVER_DASHBOARD.cmd, select Hardware and connect COM3.
With motor power disconnected, confirm the commissioning checkbox and use a
single +10% pulse. Use single-shot rising-edge triggering to capture the burst.
The -10% pulse changes D8 direction; a control interval is blanked on reversal.
Do not use Run controller for this test.

The 10% image was built in controls_lab and flashed through the NOD_G431RB programming drive with motor supply confirmed OFF. COM3 verification received 302 CRC-valid packets, including three configuration packets advertising 10%, with no faults or active PWM. No pulse command or powered motor test was performed by the assistant.

After the feedback-mode changes, locally rebuilt images include new state packets and shared configuration. These newer images have NOT been flashed. The connected board still has the earlier 10% pulse-only image until explicitly updated.
