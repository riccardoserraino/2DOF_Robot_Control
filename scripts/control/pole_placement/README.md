# Pole placement + Luenberger observer

State feedback on angle and speed with an integral state, gains by pole placement on the
identified motor model; the speed comes from a Luenberger observer. Same code for simulation
(`Model_pp_obs.slx`) and robot (`CNC_pp_obs.slx`). Back to the [scripts README](../../README.md).

## Files

| file | what it does |
|---|---|
| `pole_place.m` | **the design**: from `wn`, `zeta`, `ifac`, observer poles to the gains in the workspace, with the requirement table (PM, Ms, wc, chatter, slowest pole, peak voltage) |
| `pp_robot_tests.m` | **test session**, sim or robot, one section at a time: list of tests, design, build/connect/start, save, analysis (KPIs against a parameter, voltage zoom) |
| `pp_robot_tests_backup.m` | the same session with every tuning choice already filled in |
| `pp_tune.m`, `pp_tune_analyze.m` | sweeps in simulation and their analysis (table, figures, ranking) |
| `pp_optimize.m` | numerical search, used only as a check of the hand tuning |
| `tools/` | GUIs: `move_poles` (poles by hand), `slide_params` (sliders on the parameters) |
| `utils/` | functions used by the scripts above (`pp_core` gains and checks, `pp_test_design` design of a test, metrics, ...) |
| `docs/` | lab sheets and reports of the tuning |

## Parameters

- `wn`, `zeta`: pair of controller poles (bandwidth, damping); `ifac`: integral pole
  `lambda = ifac*zeta*wn`; `p_obs`: observer poles [rad/s].
- Requirements (checked in `pole_place`): PM ≥ 60°, Ms ≤ 1.6, wc ≤ 40 rad/s, chatter ≤ 0.25 V,
  slowest pole ≥ 10 rad/s, peak voltage ≤ 4.8 V.

## Tuning in sequence (`pp_robot_tests.m`)

One parameter per step, the ones chosen before stay fixed:
observer → `wn` (fixes the crossover wc) → `zeta` → `ifac`. After each step the chosen value is
written in `pp_fix`; in the next steps `wn` is re-solved so that wc stays the same
(`utils/pp_test_design.m`), so only the parameter of the step changes. Simulation first, then the
same tests on the robot (build after every design).
