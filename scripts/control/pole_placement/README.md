# Pole placement + observer

State feedback with integral action, a Luenberger observer for the speed, and feedforward
from the motor model, for the two joint motors (3165, 3166).

All the scripts design the **same controller** with the **same requirements**: they are only
different ways to choose the poles (a sweep, a search, sliders, by hand). Use them together to
evaluate a design.

## Files

| file | what it does |
|---|---|
| `utils/pp_core.m` | main logic of the sweep: gains (Ackermann), requirement values, Simulink variables |
| `pp_tune.m` | **sweep**: simulates every combination of `wn`, `zeta`, `ifac`, observer and writes a report |
| `pp_tune_analyze.m` | reads the report, applies the tolerances, ranks the designs by tracking/contour error |
| `pp_optimize.m` | **search on the trajectory errors**: from a start design (e.g. the `pp_tune` winner), Nelder-Mead on `wn zeta ifac` with `pair = 'complex'` (design A, zeta < 1) or `'real'` (design B, zeta >= 1); designs that fail the requirements are not simulated, the others are scored on tip and contour error |
| `utils/pp_metrics.m` | joint, tip, contour error and HF voltage of a saved run: shared by `pp_tune_analyze` and `pp_optimize` |
| `pole_place.m` | **final design**: `mode = 'params'` (chosen `wn zeta ifac obs`) or `mode = 'poles'` (3 poles per motor, e.g. from explore_poles) → gains, requirement table, poles, Simulink variables, through `pp_core` |
| `tools/explore_poles.m` | GUI, one motor: drag the poles in the plane, see step, load step, Bode and requirements |
| `tools/tune_poles.m` | GUI, both motors: sliders on `wn`, `zeta`, `ifac`, requirements of both motors |
| `utils/pp_setup.m` | motor models, PID, **requirements, tolerances and observer speed** of all the tools |
| `utils/pp_check.m` | the requirement list of one motor (effective limits, violation `v`) |
| `utils/pp_pattern.m` | any 3 poles → `wn`, `zeta`, `ifac`, `lambda` and the `pp_tune` label |
| `utils/pp_gains.m`, `closed_loop.m`, `pp_simulink.m` | gains, loop simulation and margins, Simulink variables (used by the two GUIs) |

## The poles

Each joint has 5 closed-loop poles (separation principle: chosen independently):

- **the pair**, roots of `s^2 + 2*zeta*wn*s + wn^2`: `wn` = speed (bandwidth), `zeta` = damping.
  `zeta < 1`: complex conjugate (design A); `zeta > 1`: two real poles (design B, product
  `wn^2`, sum `2*zeta*wn`);
- **the integral pole** `-lambda`, `lambda = ifac*zeta*wn` (a multiple of the real part of the
  pair): it removes friction and model errors;
- **two observer poles** `obs_factor x` the fastest controller pole (`req.obs_factor` in
  `utils/pp_setup.m`, `des.obs_factor` in `pole_place.m`, `obs_list` in `pp_tune.m`). Guideline:
  only 2-3 times faster than the controller.

`utils/pp_pattern.m` converts any 3 poles (also the 3 real poles of design B) into
`wn, zeta, ifac`: the slowest real pole is `lambda`, the other two the pair. So every tool
prints the same label `wn<wn> z<zeta> i<ifac> obs<f>` that `pole_place.m` rebuilds exactly.

## Requirements

Loop opened at the motor input, `L = -Cy*G`, with the 4.5 ms loop delay, **worst motor**.

| requirement | limit (`pp_tune`) | tolerance (`pp_tune_analyze`) | effective | why |
|---|---|---|---|---|
| peak voltage (3 deg step) | ≤ 4.8 V | -20 % | ≤ 3.84 V | margin from the 6 V saturation |
| phase margin PM | ≥ 45 deg | -5 % | ≥ 47.25 deg | little ringing at the corners, delay margin |
| gain margin GM | ≥ 6 dB | 0 | ≥ 6 dB | gain error margin (Ms ≤ 1.6 already gives ≥ 8.5 dB) |
| Ms = max \|1/(1+L)\| | ≤ 1.6 | 0 | ≤ 1.6 | robustness to every model error |
| chatter | ≤ 0.25 V | 0 | ≤ 0.25 V | voltage jump from one encoder count |
| slowest pole | ≥ 10 rad/s | 0 | ≥ 10 rad/s | integral errors gone in ~0.4 s |
| crossover wc | ≤ 40 rad/s | +5 % | ≤ 42 rad/s | model reliable, low noise amplification |
| crossover wc (target) | ≥ 20 rad/s | 0 | ≥ 20 rad/s | at least the PID bandwidth |
| wc mismatch of the motors (target) | ≤ 15 % | 0 | ≤ 15 % | same bandwidth on both axes = no shape distortion |

The values live in four places that must stay equal: `lim` in `pp_tune.m`, `tol` and `tgt` in
`pp_tune_analyze.m`, `req` in `pp_optimize.m` (limit and tolerance side by side), and sections
1-2 of `utils/pp_setup.m` (read by explore_poles and tune_poles). `pole_place.m` checks the
limits without tolerances. Overshoot and settling are not used: with `beta = 1` on
trajectories the step always overshoots.

### Requirement workflow

1. **Limits** (`pp_tune.m`, `lim`): the physical guard rails. A design that breaks one is
   marked `*` in the report.
2. **Tolerances** (`pp_tune_analyze.m`, `tol`): how much each limit may be missed (`> 0`) or
   must be beaten (`< 0`). Effective limit = `lim*(1 + tol)` for `≤`, `lim*(1 - tol)` for `≥`.
   Only the designs inside every effective limit are **accepted** and ranked.
3. **Targets** (`pp_tune_analyze.m`, `tgt`): wc window [20, 40], mismatch ≤ 15 %, PM, GM, Ms:
   among the accepted designs they choose the **overall best with coherent margins**.
4. **Search** (`pp_optimize.m`): limits + tolerances decide which designs may be simulated;
   among those, the cost is the tip and contour error relative to the first accepted design.
5. **Final check** (`pole_place.m`): the chosen label is rebuilt and the table printed again.

## Workflow

1. **Check the trajectory.** `scripts/trajectory/check_trajectory.m` with this controller.
2. **Get a feeling of the design space (optional).** `tools/tune_poles.m` (both motors, sliders)
   or `tools/explore_poles.m` (one motor, drag the poles): every requirement and wc, PM, GM, Ms,
   chatter are updated live, with the `pp_tune` label of the current poles.
3. **(Optional) a quick look with the GUIs** before a sweep, to choose its ranges.
4. **Sweep: `pp_tune.m`.** Choose `traj_id` and the lists `wn_list`, `zeta_list`, `ifac_list`,
   `obs_list`. It simulates every combination, saves each run in `data/sim/` and writes
   `pp_tune_<date>_<time>.txt`.
5. **Rank: `pp_tune_analyze.m`, right after the sweep** (it needs the `.mat` files). Tracking
   (joint RMS, tip RMS/max) and contour (RMS/max) errors decide the ranking; the final report
   gives the best per observer, per requirement and per metric, and the overall best with
   coherent margins. Saved in `data/sim/analysis_pp_tune_<date>_<time>.txt`.
6. **Clean up.** Delete the `.mat` run files, keep the two `.txt` files of each sweep.
7. **Refine (optional): `pp_optimize.m`.** Start it from the winner of the analysis, same
   observer, `pair = 'real'` (or `'complex'` for design A). About 40 simulations; it prints the
   best label and keeps its run for `validate_controllers.m`.
8. **Final design: `pole_place.m`.** Copy the chosen label into its Settings (`mode = 'params'`),
   or the poles printed by explore_poles / tune_poles (`mode = 'poles'`, one set per motor), and run it.
   Put the same observer factor in `req.obs_factor` of `utils/pp_setup.m` so the tools agree.

## How the parameters move the performance

Two kinds of performance, often in conflict: the best design is usually the one that pushes
the **active** limits (Ms, PM, wc max) and no further.

**Frequency domain (robustness, noise): PM, GM, Ms, wc, chatter**
- lower `wn` → lower wc → less phase lost in the delay (`wc*Td` rad), higher PM and GM, lower Ms,
  lower chatter and peak voltage;
- `zeta < 1` (complex pair) → resonance near wc: low PM, high Ms. `zeta` 1.1-1.35 → PM rises,
  Ms stays ~1.5, wc rises (the pair splits into a slow and a fast real pole); beyond ~1.5 the
  slow pole drops under 10 rad/s and the fast one brings chatter and a faster observer;
- lower `ifac` → the integrator adds less phase lag near wc → more PM, lower Ms; bounded below
  by the slowest pole limit `lambda = ifac*zeta*wn ≥ 10`;
- slower observer (factor 2-3) → lower controller gain at high frequency → less chatter, but
  more phase lag near wc → less PM; faster observer → the opposite;
- requirements that protect it: PM, GM, Ms, wc max, chatter.

**Time domain (trajectories): tracking error RMS/max, contour error RMS/max**
- with feedforward, the error is what the feedback leaves of model errors, friction and delay:
  `e ≈ S*(disturbance)`, so a larger bandwidth (higher `wn`, wc) → smaller `|S|` at the path
  frequencies → smaller tracking RMS;
- higher `ifac` (faster integral) → friction removed sooner after reversals → smaller max error
  at the corners;
- faster observer → better speed estimate → smaller error (paid in chatter);
- contour error is the error normal to the path: it stays small when both axes have the **same**
  dynamics (wc mismatch ≤ 15 %) and when the pair does not ring (`zeta ≥ ~0.9`, PM high) at
  the corners;
- peak voltage below the saturation keeps the loop linear (saturation ruins the tracking),
  chatter low avoids vibrations (HF voltage in `pp_tune_analyze`);
- requirements that protect it: wc min, slowest pole, wc mismatch, peak voltage, chatter.
