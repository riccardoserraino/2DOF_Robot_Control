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
  figure eight, 5 laps each at 1/5 ... 5/5 of the top speed, last lap ~6 V, 47.5 s). Runs the three design scripts, each in its own
  workspace, and puts every design in the **base workspace** (all the controllers use the
  identified `k`/`tau_load`, the `Model_*` simulate the `*_plant` motor): to change a design during
  the session, run only its script (e.g. `pid_tune`). It writes `traj_ref`
  and checks the models without changing any block (`scripts/setup_tools/prepare_cnc_model.m`):
  a From Workspace block `traj_ref` in front of the inverse kinematics (to add by hand in every
  `CNC_*.slx`), switches on the trajectory, reference rate limiters faster than the joints
  (`prova_finale` reaches 147 deg/s). Lines with `!!` are to fix by hand. It sets in memory only
  Stop time and External mode buffer: keep the models open during the session.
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

> [!NOTE]
> **Multibody link geometry.** In every `Model_*.slx` the blocks **Link 1-4** (subsystem
> **mechanical kinematics**) load `scripts/link.step`. The model's `PostLoadFcn` sets its full
> path from where the `.slx` is, so it works on any PC without changes.

## Authors

- Riccardo Serraino — [GitHub](https://github.com/riccardoserraino) | [LinkedIn](https://www.linkedin.com/in/riccardoserraino/)
- Giuliano Livi — [GitHub](https://github.com/Giuliano-Livi) | [LinkedIn](https://www.linkedin.com/in/giuliano-livi-524a81335/)
- Enrico Castelli — [GitHub](https://github.com/chettante) | [LinkedIn](https://www.linkedin.com/in/enrico-castelli-4a3b16323/)
- Matteo Giovanelli — [GitHub](https://github.com/mattigiova22) | [LinkedIn](https://www.linkedin.com/in/matteo-giovanelli-4a0029230/)
