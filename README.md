# Prusa MK4S (PPP) Contour Control: Independent PID vs Cross-Coupled Control

Simulation study for ECE 455/555. Team: Kesler Atkinson, Jacob Eilenberg, Caden Tolentino, Jordan Carr, Alaric Ani.

## Quick start (MATLAB, also runs in GNU Octave 8+)
```matlab
setup_paths
run_one_case       % sanity check: circle at 3 speeds, 3 controllers (~10 s)
run_test_matrix    % 3 controllers x 5 paths x 3 speeds = 45 runs
run_feed_sweep     % PID and CCC, 25-400 mm/s, max feed under tolerance
make_plots         % figures -> analysis/results/figs
```
Every parameter lives in `model/mk4s_params.m`. Change values there, not in the scripts.

## Repo structure
| Folder | Contents |
|---|---|
| `model/` | `mk4s_params.m` (all parameters), `true_plant.m` (nominal x mismatch), `plant_step.m` (RK4 plant) |
| `controllers/` | `ctrl_ff.m` (nominal-model feedforward), `ctrl_pid.m`, `ctrl_ccc.m`, `design_gains.m` |
| `trajectories/` | `path_segments.m` (line, square, circle, fig8, helix), `make_trajectory.m` (S-curve speed profile) |
| `sim/` | `run_sim.m` (control loop), `contour_error.m` (nearest-point contour error) |
| `analysis/` | `compute_metrics.m`, `write_summary_csv.m`, `results/` (.mat, .csv, figs) |

## Model summary
Each axis: `m*xdd = u - b*xd - Fc*tanh(xd/vs) - (m*g on Z)`. The force is saturated at
`Fmax`, which comes from motor torque and the transmission. The sensor is quantised at
step resolution, and there is a one-sample computation delay. The true plant is the
nominal model times the mismatch scales (X is 25% heavier than nominal, Y is 10% lighter).

## Controllers
- **ff**: open-loop nominal-model feedforward (the baseline).
- **pid**: per-axis PID with pole placement at `m(s+wc)^3`, a filtered derivative, and back-calculation anti-windup.
- **ccc**: PID plus a contour PD term `cKp*ec + cKd*d(ec)/dt`. It uses one scalar gain on all axes, so the force acts along the path normal.

## Metrics
- **Contour error**: the distance from the true tool position to the nearest point on the path, perpendicular to the tangent.
- **Closed paths** (square, circle, fig8): the nearest-point search wraps around the path.
- **Open paths** (line, helix): the end segments are extended past the end points, so overshooting an end point counts as tracking error, not contour error.
- **Headline metric**: the highest feed with max contour error at or below `P.metrics.tol` (0.1 mm).

## AI usage disclosure / Contributions
(fill in)
