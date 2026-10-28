# Verification record

Historical record: paths below describe the layout at the time of those runs.
Active MATLAB files now live in `matlab/`; existing local result directories
were not relocated. See [the repository map](REPOSITORY_MAP.md) for current paths.

Executed in MATLAB R2025b on this machine.

- Core automated tests passed (test_results.log): original-simulator baseline equivalence, derived parameter rebuilding, metrics, checkpoint/resume, candidate transfer, error capture.
- All 13 presets: grids constructed and one short representative simulation from each completed (preset_checks.log). This does not mean every full preset grid has been run.
- Positive delay and seeded nonzero measurement noise reproduced exactly on repeated runs.
- Full wheel example: 25 cases, 8 seconds requested per case; 21 pass, 4 fail acceptance, 0 simulation errors.
- Example wheel results: results/tp97bab12a_0651_49a0_b118_8d32509dde13. Both generated heatmaps available there; recovery map visually inspected.
- Example acceptance criteria are provisional and not hardware validation.

The deliberately invalid-wheel test produces a saved error experiment; this is expected and verifies error recording. The short 2-second checkpoint tests do not satisfy the settling criteria; this is also expected.

The supplied originals remain unchanged in legacy/. All new active implementation is outside legacy/.
