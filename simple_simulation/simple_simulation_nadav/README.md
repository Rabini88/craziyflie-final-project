# simple_simulation_nadav

Full explanation (Hebrew, with figures): [docs/control_report_he.md](docs/control_report_he.md)

A small, readable simulation of the Crazyflie 2.1 Brushless (CFB):

- nonlinear Newton-Euler equations of motion, solved as an ODE with `scipy.integrate.solve_ivp` (RK45)
- Mellinger (geometric) controller, same structure as `controller_mellinger.c`
- error-state EKF, same structure as the firmware's `kalman_core.c` (IMU predict, ToF / extPos / extPose updates)

Everything is in SI units. Angles are in radians inside the code (degrees only in plots). Rotations are quaternions `[w, x, y, z]`, body to world. Euler angles are used only for plotting.

## Setup

From the repository root:

```bash
python -m venv .venv
.venv\Scripts\activate            # macOS / Linux: source .venv/bin/activate
pip install -r simple_simulation/simple_simulation_nadav/requirements.txt
cd simple_simulation/simple_simulation_nadav
python -m pytest                  # 5 tests, should pass
```

## Minimal example

```bash
python -m cfsim.run_sim                                  # figure-8, EKF in the loop, mocap extPose
```

Output: plots and a `summary_*.json` in `results/` (created on first run, git-ignored).

| Command | What it does |
| --- | --- |
| `python -m cfsim.run_sim --traj step --duration 10` | 0.5 m step in x |
| `python -m cfsim.run_sim --traj circle --mocap pos` | circle, mocap gives position only (extPos) |
| `python -m cfsim.run_sim --truth` | controller uses the true state instead of the EKF |
| `python -m cfsim.compare_mocap_modes` | extPos vs extPose with a small gyro bias |
| `python -m cfsim.diagrams` | block diagram of the loop and the motor layout |

## How the loop works

Every control period (2 ms, 500 Hz):

1. sensors read the true state and add noise (IMU every step, mocap at 100 Hz, ToF at 25 Hz)
2. EKF: predict at 100 Hz with averaged IMU, then update with the measurements that arrived
3. trajectory gives desired position, velocity, acceleration, yaw
4. Mellinger controller gives thrust `T` [N] and torques `tau` [N m]
5. mixer gives 4 motor thrusts [N], clipped to `[0, f_max]`
6. `solve_ivp(..., method="RK45")` integrates the physics over 2 ms with the motor commands held constant

## Modules: inputs and outputs

| Module | Main function | Inputs | Outputs |
| --- | --- | --- | --- |
| `params.py` | dataclasses | - | all parameters (SI). Guesses are marked `TODO-SYSID` |
| `dynamics.py` | `QuadrotorDynamics.derivative(t, x, f_cmd)` | state `x` (17): p [m], v [m/s] world, q, omega [rad/s] body, f [N]. `f_cmd` (4) [N] | `x_dot` (17) |
| `mixer.py` | `Mixer.wrench_to_forces(T, tau)` | `T` [N], `tau` (3) [N m] body | motor thrusts (4) [N] |
| `controller_mellinger.py` | `MellingerController.compute(ref, pos, vel, q, omega)` | reference, position [m] and velocity [m/s] in world, quaternion, gyro [rad/s] | `T` [N], `tau` (3) [N m] |
| `ekf.py` | `predict(acc, gyro, dt)`, `update_position`, `update_pose`, `update_tof` | IMU [m/s^2], [rad/s], dt [s]. mocap position [m] and quaternion. ToF distance [m] | estimate: `position`, `velocity_world`, `quaternion`, `std()` |
| `sensors.py` | `imu(x)`, `mocap(x)`, `tof(x)` | true state | noisy measurements |
| `trajectory.py` | `Trajectory(kind)(t)` | time [s] | `RefPoint`: pos, vel, acc, yaw, yaw_rate |
| `simulator.py` | `run_simulation(cfg, ...)` | config and parameters | log dictionary (time series) |

## Assumptions and limits

- Parameters are first guesses, except the motor time constant (50 ms, Gräfe et al., ICRA 2026). System identification will replace them.
- Motor model: thrust with a first-order lag. No RPM-squared curve yet.
- No ground effect, downwash or blade flapping. Linear drag only.
- No radio delay between mocap and the drone.
- Floor: the drone simply cannot go below z = 0.
- Motor spin directions follow the yaw row of the mixer. To be checked against the Bitcraze docs.
