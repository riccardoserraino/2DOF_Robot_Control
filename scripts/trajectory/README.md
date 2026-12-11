# Trajectories

Reference paths for the pen and their check against the joint limits. Back to the
[scripts README](../README.md).

Two systems:

| | files | used by |
|---|---|---|
| **A**: function of time, `[x,y,vx,vy,ax,ay] = f(t)` | `square_single`, `square_speeds`, `circle_single`, `triangle_single`, `star_single`, `rhombus_single`, `eight_single`, `traj_sequence`, `kf_data_collection`; `traj_select` (id → file) | MATLAB Function blocks of the models |
| **B**: whole path computed in advance, `traj.dati = [t x y vx vy ax ay]` | `genera_traiettoria` (`prova_finale`, `quadrato`, `rombo`, `cerchio`, `saturazione_*`, `raccolta_dati`, `fermo`) | From Workspace `traj_ref` (`setup.m`, robot tests) |

- **`check_trajectory.m`**: joint angles, speeds and feedforward voltage of an A path; run it
  before using a new path. **`traj_levels.m`**: lap table for the plots.
- `genera_traiettoria` has its own check (`verifica`).

**Joint limits.** The safe square from `model_id/singularities_check.m` is $`|q| \le 24.4°`$
for both joints; the A paths stay at about 20° to leave room for the tracking error. Some shapes
of `prova_finale` (square, rhombus) reach about 25–26° on one joint, with the other far from
the limit: never both joints near -24.4° at the same time. Check new paths before the robot.
