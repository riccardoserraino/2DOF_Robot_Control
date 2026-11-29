# 2DOF Robot Control - Coupled MIMO System

Control of the **2 DOF Robot** by *Quanser*, emulating a CNC machine: two rotary servos drive a
**four-bar linkage**, and the pen (point **C**) has to follow a path in the plane.
The two motors are coupled through the linkage, so the system is MIMO.

<p align="center">
  <img src="docs/img/structure.png" alt="Quanser CNC plotter in home configuration with joints A-E" width="750"/>
  <br/><sub>Home configuration (image: Quanser CNC documentation).</sub>
</p>

We built a **Simulink model of the machine** (Simscape Multibody linkage from the CAD, driven
by the identified motor models with friction and delay) to test every controller **offline** and
check how it works in simulation before running it on the real robot with **QUARC**.

## Workflow

```mermaid
flowchart LR
    A[Model identification<br/>motor + kinematics] --> B[Trajectories<br/>safety check, speeds]
    B --> C[Controller design]
    C --> D[Model_*.slx<br/>simulation]
    D --> E[CNC_*.slx<br/>real robot]
    D --> F[Compare runs]
    E --> F
```

| step | what | details |
|---|---|---|
| 1 | Motor model, identification, kinematics, singularities, friction | [model_id/README](scripts/model_id/README.md) |
| 2 | Paths, joint safety check, speed levels for benchmarking | [trajectory/README](scripts/trajectory/README.md) |
| 3 | Controllers: PID + feedforward, pole placement + observer, ... | [scripts/README](scripts/README.md#controllers) |
| 4 | Simulation, then the real robot | `slx/` (below) |
| 5 | Saving runs and comparing controllers | [plot/README](scripts/plot/README.md) |

Start from the [scripts README](scripts/README.md) for the overall workflow.

## Comparing the three controllers on the robot

```matlab
setup     % asks: robot (CNC_*) or simulation (Model_*); designs, trajectory, the three models ready
start     % runs pid_ff -> pp_obs -> LQG one after the other, saves and compares them
```

In simulation (`Model_*.slx`) there are no dialogs and the runs go to `data/sim/comparisons/`:
useful to test the whole chain before the robot. Every model (CNC and Model) needs the From
Workspace block `traj_ref` in front of the inverse kinematics.

- **`setup.m`** (settings at the top: trajectory, default `prova_finale` = square, rhombus, circle,
  5 laps each with periods 8 6 4 3 2 s, 79.5 s). Runs the three design scripts, each in its own
  workspace, and puts each design in the **model workspace** of its model (pole placement uses the
  "plant" `k`/`tau`, PID and LQG the identified ones: each model reads its own). It writes `traj_ref`
  and checks the models without changing any block (`scripts/setup_tools/prepare_cnc_model.m`):
  a From Workspace block `traj_ref` in front of the inverse kinematics (to add by hand in every
  `CNC_*.slx`), switches on the trajectory, reference rate limiters faster than the joints
  (`prova_finale` reaches 147 deg/s). Lines with `!!` are to fix by hand. It sets in memory only
  Stop time and External mode buffer. Run it again after changing a design.
- **`start.m`**: for each model a dialog (robot at home?), Build, Connect, Start, wait for the end,
  save, dialog with the tracking error (keep / repeat / abort). It runs on a timer, so the command
  window stays free: `cnc_sequence('status')`, `cnc_sequence('abort')`. Runs saved in
  `data/lab/comparisons/<yyyy-mm-dd_HH-MM>_<trajectory>/<n>_<model>_<date>_<time>.mat`.
- **`compare_controllers`** (called at the end, or `compare_controllers(folder)` later): the same
  signals for every controller. One figure per shape (columns = controllers: XY path with the laps
  coloured by speed, tracking error, contour error, voltages), indices per lap against the speed,
  overview of the run. Tables and figures in `<folder>/analysis/` (`laps.csv`, `summary.csv`, png, fig).

## Repository structure

```text
matlab/
├── data/        identification experiments (id/), simulation runs (sim/), robot runs (lab/)
├── docs/img/    README images
├── scripts/     parameters.m, model_id/, trajectory/, control/, plot/, run_and_save.m
└── slx/         Simulink models
```

| | simulation | real robot (QUARC) |
|---|:---:|:---:|
| PID + feedforward | `Model_pid_ff.slx` | `CNC_pid_ff.slx` |
| Pole placement + observer | `Model_pp_obs.slx` | `CNC_pp_obs.slx` |
| LQG: Kalman filter + LQR + feedforward | `Model_LQG.slx` | `CNC_LQG.slx` |

> [!IMPORTANT]
> Paths are relative: run `check_trajectory.m` from the repository root (`matlab/`) and the
> `model_id/` scripts from their own folder (see the [scripts README](scripts/README.md)).
> `CNC_pid_ff.slx` loads `data/multisine_design.mat` at start-up: run
> `scripts/model_id/multisine_design.m` once if the file is missing.

> [!WARNING]
> **Multibody link geometry path.** In both `Model_*.slx`, the blocks **Link 1-4** inside the
> **Mechanical kinematics** subsystem load `scripts/link.step` from an **absolute path** set on
> the author's PC. After cloning, open each of the four blocks and set its geometry file to the
> `link.step` on your machine, otherwise the model will not compile.

## Authors

- Riccardo Serraino — [GitHub](https://github.com/riccardoserraino) | [LinkedIn](https://www.linkedin.com/in/riccardoserraino/)
- Giuliano Livi — [GitHub](https://github.com/Giuliano-Livi) | [LinkedIn](https://www.linkedin.com/in/giuliano-livi-524a81335/)
- Enrico Castelli — [GitHub](https://github.com/chettante) | [LinkedIn](https://www.linkedin.com/in/enrico-castelli-4a3b16323/)
- Matteo Giovanelli — [GitHub](https://github.com/mattigiova22) | [LinkedIn](https://www.linkedin.com/in/matteo-giovanelli-4a0029230/)
