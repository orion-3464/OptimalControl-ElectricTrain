# Codex-assisted numerical replay · Electric train · Constrained trajectory tracking

How much of a one-metre initial error can time-varying feedback recover with a 2 A current limit?

![Position, speed and current](assets/result.png)

| Run | Final position (m) | Final velocity (m/s) |
|---|---:|---:|
| Nominal | 9.992845 | 0.002337 |
| Offset, open loop | 8.992845 | 0.002337 |
| Offset, TVLQR | 9.992844 | 0.002398 |

## Method

The plant follows ds/dt = v and dv/dt = u − 0.5v − 0.1v². Over ten seconds, minimize the integral of 10vu + 0.3u² plus 1000((s(T)−10)² + v(T)²). The targets are soft. Pontryagin stationarity gives the clipped current −(10v + pᵥ)/0.6. A two-point boundary-value solver determines state and costate trajectories.

Linearize about the nominal trajectory, integrate the Riccati equation backwards with Q = 4I, R = 2 and P(T) = 40I, then clamp combined feedforward and feedback current. Electrical resistance remains 0.3 throughout. Local feedback has no global optimality guarantee.

Run `validate_train` in MATLAB for independent bvp4c and ode45 replay. Tests check boundary residuals, nonlinear forward replay and four initial offsets. The 2 µm numerical tolerance checks solver consistency within this idealized model.

Adapted from Nikolaos Kordas’s individual NTUA exercise. The plant and objective came from the assignment. The revision separates design and replay, fixes resistance reuse and limits total current.

## Reproduce locally

Tested on Linux with Python 3.13.5. From this repository in a clean virtual environment, run

```bash
python -m pip install -r requirements.txt
python -m unittest -v
python demo.py
```

The demo prints numerical results and regenerates plots in `assets/`. The workflow runs the Python checks only. Course handouts and starter packages are excluded. The code, tests and documentation in this revision were developed with Codex assistance.
