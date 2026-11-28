# simple_simulation: Crazyflie 2.1 Brushless with Lee's geometric (SE(3)) controller

A small, transparent numpy simulator for understanding quadrotor control. Every physics and
control line is commented with the paper equation it implements:

- **Lee, Leok & McClamroch (2010)**, *Geometric tracking control of a quadrotor UAV on SE(3)*, IEEE CDC
  (dynamics and controller).
- **Gräfe, Scherer, Hönig & Trimpe (2026)**, *How to Model Your Crazyflie Brushless*, ICRA,
  arXiv:2603.05944 (vehicle and motor parameters).

Design decisions, sources, and the z-down → z-up migration guide: [`DECISIONS_LOG.md`](DECISIONS_LOG.md).

## Conventions

| Item | Convention |
|---|---|
| Units | SI everywhere (m, s, kg, N, N·m, rad, rad/s) |
| Angles | radians in code; degrees only in printed/plot text |
| Rotations | rotation matrices (DCM, body → inertial); no Euler angles |
| Frames | Lee's **z-down** inertial frame (altitude = −z), body forward-right-down; `frames.py` converts to z-up |
| Timing | physics RK4 at 1 kHz, controller at 500 Hz (zero-order hold) |

## Minimal reproducible example

From the repository root (Python 3.10):

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

python -m simple_simulation.run step --save plots/ --no-show
```

Expected output:

```
step: motors=ideal rates=fd  final |e_x| = 0.0000 m, max |e_x| = 1.225 m, Psi<1 from t = 0.000 s
saved plots/step_ideal_fd.png
```

The same thing from Python:

```python
from simple_simulation.sim import simulate
from simple_simulation.trajectories import SCENARIOS

log = simulate(SCENARIOS["step"])          # 5 s step from (0, 0, 1 m) to (1, 0.5, 1.5 m)
x = log["x"][-1]
print(f"x={x[0]:.3f} m, y={x[1]:.3f} m, altitude={-x[2]:.3f} m")
# -> x=1.000 m, y=0.500 m, altitude=1.500 m
```

## More runs

```bash
python -m simple_simulation.run --list                       # all scenarios
python -m simple_simulation.run flip --save plots/            # Lee's upside-down recovery, ideal rotors
python -m simple_simulation.run flip --motors graefe --save plots/   # ... with real Crazyflie motors
python -m simple_simulation.run figure8 --rates zero --save plots/  # without the Omega_d feed-forward
```

Options: `--motors ideal|graefe`, `--rates fd|zero`, `--no-guards`, `--save DIR`, `--no-show`.
A plot window needs a display and `tkinter` (`sudo apt install python3-tk`); otherwise use `--save`.

## Tests

```bash
python -m unittest discover -s simple_simulation/tests -t .     # 39 tests, ~30 s
```

## Files

| File | What | Equations |
|---|---|---|
| `so3.py` | hat, vee, Ψ, re-orthonormalisation | Lee (8), (9) |
| `params.py` | Crazyflie Brushless parameters, scaled gains | Gräfe Table II, (9), (10); Lee §IV |
| `motors.py` | × mixer, motor lag, thrust limits | Gräfe (5)–(10); Lee (1) for "ideal" |
| `dynamics.py` | rigid body on SE(3), RK4 | Lee (2)–(5) |
| `controller.py` | geometric tracking controller | Lee (6), (7), (10)–(12), (15), (16) |
| `trajectories.py` | hover, step, figure8, Lee case I (helix), Lee case II (flip) | Lee §IV |
| `sim.py` | simulation loop | — |
| `frames.py` | z-down ↔ z-up adapter | DECISIONS_LOG M1 |
| `run.py` | command line + plots | — |
| `tests/` | unit and scenario tests | — |
