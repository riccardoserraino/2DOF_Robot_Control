# LQG: Kalman filter + LQR + feedforward

Back to the [scripts README](../../README.md).

One controller per motor (3165, 3166), robot model `slx/CNC_LQG.slx`, simulation model
`slx/Model_LQG.slx`:

- **Kalman filter** (continuous, `lqe`) on the augmented state `[theta, omega, d]`, where `d` is an
  input disturbance in volts (friction, load, model errors). `Q_omega` and `Q_d` maximize the
  innovation log-likelihood on bench data; `R` comes from the encoder quantization,
  `(2*pi/4096)^2/12`, multiplied by `fattore_Rn` for the filter used in the loop (slower observer,
  quieter voltage).
- **LQR** with Bryson weights `theta_max_lqr`, `omega_max_lqr`, `u_max_lqr`:
  `u = -K*[theta_hat - theta_ref; omega_hat - omega_ref] - d_hat - u_ff`.
- **Feedforward** `u_ff = (omega_ref + tau*alpha_ref)/k` from the inverse kinematics.

Model coordinates: `theta_model = -theta_encoder` (a positive voltage gives a negative encoder angle).
The trajectory comes from a From Workspace block (`Data = traj_ref = [t x y vx vy ax ay]`),
written by `setup.m` with `genera_traiettoria` (`scripts/trajectory/`).

## Files

| file | what it does |
|---|---|
| `datiKFProcessing.m` | Kalman (Q by log-likelihood, R, `fattore_Rn`) + LQR (Bryson) for both motors -> `data/lqg/kf_lab.mat` |
| `KF.m` | log-likelihood scan of Q, called by `datiKFProcessing.m` |
| `salva_dati_kf.m` | after a run with the trajectory `raccolta_dati` ("Data Identification" blocks active): `data/lqg/dati_lab_XXXX.mat` |
| `lqg_root.m` | root of the repository (paths) |
| `analysis/salva_prova.m` | saves the run just done (all the signals + Kalman/LQR + trajectory phases) in `data/lqg/prove/` |
| `analysis/analizza_prova.m` | all the LQG plots of one run: XY, tracking/contour error, observer, voltage split (LQR theta / omega / d / ff), noise spectrum, indices per lap |
| `analysis/leggi_segnale.m` | reads a To Workspace signal in any format |

Data in `data/lqg/`: `kf_lab.mat` (filters and gains in use: R x20 / x10, `theta_max` 10 deg),
`dati_lab_3165.mat` / `dati_lab_3166.mat` (bench data of the Kalman filter),
`stime_kf_motoreXXXX.mat` (estimates on those data), `prove/` (LQG runs saved by `salva_prova`).

## Workflow

```matlab
% comparison with the other controllers: see the main README (setup + start)

% one LQG run with its own analysis
%   setup.m: setup_cfg.models = {'CNC_LQG'}, setup_cfg.trajectory = '...'
setup                  % -> Build, Connect, Run of CNC_LQG.slx
salva_prova('nota')    % data/lqg/prove/<date>_<trajectory>_nota.mat
analizza_prova         % or analizza_prova('ultima')

% new Kalman filter (only when needed)
%   setup.m: setup_cfg.trajectory = 'raccolta_dati', models {'CNC_LQG'},
%   "Data Identification" blocks active, run on the robot, then:
salva_dati_kf          % data/lqg/dati_lab_3165.mat, dati_lab_3166.mat
datiKFProcessing       % data/lqg/kf_lab.mat  -> run setup again
```
