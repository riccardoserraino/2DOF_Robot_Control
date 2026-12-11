# Scripts

Run `setup` from `matlab/` first: it adds every folder below to the path.

| folder / file | what it holds |
|---|---|
| `parameters.m` | every constant: datasheet, identified motor models, simulated plant |
| [`model_id/`](model_id/README.md) | motor model, identification, kinematics, singularities, friction |
| [`trajectory/`](trajectory/README.md) | reference paths and their joint-limit check |
| `control/` | one folder or script per controller (table below) |
| `setup_tools/` | helpers of `setup.m` / `start.m` (design runner, model check, robot sequence): not run by hand |
| [`plot/`](plot/README.md) | `plot_runs`, `validate_controllers`: errors, voltages, margins of saved runs |
| `compare/` | `compare_controllers`: same figures for several controllers |
| `report_figures/` | scripts of the report figures |
| `run_and_save.m`, `salvaprove.m` | save a run (simulation or robot) in `data/sim` or `data/lab` |
| `run_and_save_deferred.m` | the same, called by the model callbacks at the stop |

## Controllers

| controller | where | README |
|---|---|---|
| PID + feedforward | `control/pid_tune.m`, `control/pid_robot_tests.m` | – |
| Pole placement + observer | `control/pole_placement/` | [README](control/pole_placement/README.md) |
| LQG | `control/lqg/` | [README](control/lqg/README.md) |
| MPC | `control/mpc/` | – |

Same pattern for each: a design script writes the gains to the workspace, `Model_<name>.slx`
tests them in simulation, `CNC_<name>.slx` runs them on the robot, a `*_robot_tests.m` script
runs and saves the tests one at a time.
