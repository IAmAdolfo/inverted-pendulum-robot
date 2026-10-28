# Controls Lab — inverted-pendulum rover experiments

A reproducible MATLAB sweep framework built around your supplied nonlinear mechanical and signed motor models. Requires base MATLAB (tested with the installed version when test_results.log reports success); no Control System Toolbox or parallel toolbox is required.

For a file-by-file explanation of the models, firmware and visualizer, read [the code guide](../docs/CODE_GUIDE.md). Source comments explain units and assumptions without changing behavior.

## Start here

Open this folder as the MATLAB Current Folder. Do not use `addpath(genpath(...))`: legacy and result snapshots contain duplicate function names.

```matlab
lab_start
c = lab_config('smoke');
[T, folder] = lab_run(c);
lab_inspect(folder, 2)
```

`smoke` is only two runs. Example acceptance criteria are deliberately visible in `lab_config.m`: all four state errors must remain inside [0.02 m, 0.03 m/s, 0.5 deg, 2 deg/s] for at least the final 1 s; settling entry must occur by 6 s; maximum travel is 1.5 m. These are NOT team-approved requirements. Speed/current thresholds are Inf (not assessed). Edit before design selection. Simulations run 8 s by default.

## Recommended experimental sequence

1. `angle`: establish the existing design baseline, including both signs.
2. `wheel`: compare wheel sizes under common tuning and lean tests.
3. `tuning`: choose a wheel in `c.base.wheel_diameter`, then compare Q/R multipliers.
4. Select a candidate; use `lab_candidate` to carry its exact configuration and K into `battery`, `payload`, `geometry`, `traction`, `timing`, `noise`, or `validation`.
5. Review errors, failures, clearance and current demands; inspect representative traces.
6. Repeat against measured hardware parameters. Record the decision in experiment.md.

```matlab
c = lab_config('wheel');
[T, folder] = lab_run(c);
lab_plot(folder, 'wheel_diameter', 'initial_angle_deg', 'pass');
lab_plot(folder, 'wheel_diameter', 'initial_angle_deg', 'peak_displacement_m');
G = lab_rank(folder, {'wheel_diameter'});
```

Tuning:

```matlab
c = lab_config('tuning');
c.base.wheel_diameter = 0.097;
[T, tuningFolder] = lab_run(c);
G = lab_rank(tuningFolder, ...
    {'q_angle_multiplier','r_multiplier','q_position_multiplier'});
lab_plot(tuningFolder,'q_angle_multiplier','r_multiplier', ...
    'settling_time_s',struct('initial_angle_deg',10,'q_position_multiplier',1));
```

Pick a case ID belonging to a candidate that performs well over all required scenarios, not just one easy lean:

```matlab
c = lab_candidate(tuningFolder, 1, 'validation'); % replace 1 with selected case ID
[T, validationFolder] = lab_run(c);
```

## Available presets and interpretation

| Preset | Changes | Gain policy |
|---|---|---|
| smoke / angle | Initial lean | Fixed nominal K |
| wheel | Diameter and lean | Redesign K; same Q/R |
| tuning | Angle/position Q multipliers, R multiplier, lean | Redesign K |
| battery | Constant voltage per run, lean | Fixed nominal K |
| payload | Tip load and total mass; chassis stays fixed | Fixed nominal K |
| geometry | Rod length; consistent inertia and center of mass | Fixed nominal K |
| traction | Static friction allocation limit, lean | Fixed nominal K |
| current | Provisional stall-current fraction | Fixed nominal K |
| timing | Sample frequency and measurement delay | Fixed nominal K |
| noise | Synthetic state noise and seeded repetitions | Fixed nominal K |
| initial_state | Initial speed, angular rate, lean | Fixed nominal K |
| validation | Voltage, payload, traction, delay and both lean signs | Fixed candidate/nominal K |

All ranges are exploratory examples. Battery voltages are not a battery cutoff recommendation; current fractions are not continuous thermal ratings. `payload_kg` holds the nominal chassis mass fixed. Do not simultaneously sweep `payload_kg` and `total_mass`/`m_load`: define your physical mass relationship explicitly instead. Geometry is a rod-and-tip-load model, not arbitrary independent COM movement.

Axes are numeric vectors; their Cartesian product is run in deterministic order. `lab_cases(c)` previews all cases. `c.max_runs` guards against accidental enormous grids. For custom interaction studies, combine supported axes in `c.axes`. Four Q multiplier axes and `r_multiplier` are supported. Other axes can be documented rover_setup input fields. Weights cannot be swept under fixed-gain mode.

Multipliers act on Q/R directly: `state_scales / sqrt(q_multiplier)` and `force_scale / sqrt(r_multiplier)`. Increasing R means greater effort penalty. Multiplying all Q and R entries equally does not change the ideal LQR solution. This remains continuous LQR sampled with current hold, NOT discrete-time dlqr.

## Records and reproducibility

Each uniquely named results directory contains:

- `manifest.mat`: exact experiment config, case grid, nominal gain, MATLAB version and creation time.
- `code/`: actual active code snapshot. Code or config changes prevent resume.
- `runs/run_00001.mat`: case, seed, gain, derived setup, options, metrics and full trace (default).
- `summary.csv`: one row per planned case, including pending/error rows and reasons.
- `experiment.md`: experiment question, findings and decision template.
- PNG plots and `candidate_comparison.csv` when requested.

Save the returned folder path. Resume with `[T,folder]=lab_run(c,folder)` using the identical config and code. Completed checkpoints are reused; failed/error cases are also preserved. Correct their cause in a NEW experiment. MAT checkpoints are written to a temporary file then renamed. CSV is regenerated after every case. RNG state is restored after each run; each case has its own recorded deterministic seed. Seeds vary by case; this is reproducible sampling, not a paired/common-noise experiment.

The original user files are copied unchanged into `legacy/`. `continuous_lqr_sim.m` there uses obsolete `F_max`; `sample.m` uses a separate constant force model and different rod length. Neither is used by this framework. `controller.c` is a disabled placeholder and is not exported to hardware automatically.

## Metric definitions

Settling means ALL four errors remain inside tolerances from the reported entry through the simulation end, with at least hold_s remaining. A subsequent violation invalidates earlier entry. Fell and incomplete runs never pass. A finite horizon does not establish infinite-time stability.

RMS current, angle absolute-error integral, and saturation fractions are time-weighted with trapezoidal integration, not averages of adaptive ODE rows. Duplicate timestamps retain left/right control values without adding duration. Peaks and settling entry are estimates on saved ODE points, not certified continuous extrema. Saturation compares held requested current with delivered current; plain requested-force mismatch can include viscous drift and is not used alone. Voltage and current limit fractions are separate diagnostics and can overlap. RMS is per-motor current, not pack current or a thermal certification.

Errors (overspeed/no feasible current, impossible no-slip force, invalid setup, numerical problems) are separate from physical falls. Gray heatmap cells mean error/missing results. Inspect summary.csv and saved error messages. Do not interpret errors as successful recovery or discard them from candidate screening.

`lab_rank` groups over the selected design fields and ranks all-scenario pass first, then pass fraction, then worst travel. Include EVERY design axis in the grouping. It is a transparent shortlist, not an optimization claim; scenarios must be comparable. Inspect current and settling tradeoffs as well.

## Modeling limits

Ideal fast current regulation and an absorbing braking bus remain assumed. No inductance, heating, battery sag dynamics, wheel inertia, backlash, contact, slip dynamics, or actual estimator is added. Battery tests change a constant supply per run. Traction is a no-slip torque allocator and may produce feasibility errors. Delay is whole-sample state-measurement delay, rounded from seconds; actual delay is delay_samples/fs, with prehistory initialized to the initial true state. Noise is independent synthetic noise on all four states at sample times, not IMU noise passed through an observer. Delayed/noisy speed is also used for force-to-current conversion.

The recorded sampled pole radius is the zero-delay/no-noise local current-hold diagnostic. It is NOT a stability certificate for the delay/noise experiment. Fixed-gain tests freeze K but retain the modeled actuator conversion: they do not model motor-parameter identification error. For actual deployment, implement and validate sensing and actuator interfaces before using any gain.

## Verification

```matlab
lab_start
 test_lab
```

Tests cover baseline equivalence to your supplied sampled simulator, fresh derived wheel/mass/weight parameters, settling classification, adaptive-grid RMS, checkpoint/resume, candidate gain transfer, and error recording. Review test_results.log for the actual execution outcome.
