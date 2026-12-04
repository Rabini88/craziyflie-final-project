# Crazyflie 2.1 Geometric Control & Trajectory Simulation

A 6-DOF rigid-body physics simulation in Python for the **Crazyflie 2.1** quadrotor, implementing a nonlinear geometric tracking controller on $SE(3)$ paired with a smooth minimum-jerk trajectory generator.

## Overview

The simulation consists of three main modules:
1. **Quadrotor Dynamics (`QuadrotorSim`)**: 6-DOF rigid-body equations of motion (translational and rotational kinematics/dynamics) using rotation matrices on $SO(3)$ with SVD re-orthogonalization to prevent numerical drift.
2. **Geometric Tracking Controller (`GeometricController`)**: Coordinate-free nonlinear controller based on Lee et al. (2010), avoiding Euler-angle singularities (gimbal lock) and incorporating feed-forward acceleration tracking.
3. **Trajectory Generator (`generate_smooth_trajectory`)**: 5th-order (minimum-jerk) polynomial generator producing smooth position, velocity, and acceleration setpoints from start to target.

## Physical Parameters (Crazyflie 2.1 - Stock)

| Parameter | Symbol | Value | Units |
| :--- | :---: | :---: | :---: |
| Mass | $m$ | `0.027` | $\text{kg}$ |
| Inertia Matrix | $J$ | $\text{diag}(1.395, 1.395, 2.173) \times 10^{-5}$ | $\text{kg}\cdot\text{m}^2$ |
| Simulation Rate | $1/dt$ | `500` (`dt = 0.002`) | $\text{Hz}$ |

> **Note:** If additional decks (e.g., Flow deck, Multi-ranger) are mounted on the drone, update `m` and `J` in both `QuadrotorSim` and `GeometricController`.

## Requirements

- Python 3.8+
- `numpy`
- `matplotlib`

Install dependencies inside your virtual environment:
```bash
pip install numpy matplotlib
```

### WSL Users (Interactive Plots)
If running on WSL (Linux on Windows) with interactive plots (`TkAgg`):
```bash
sudo apt-get install python3-tk
```
Make sure an X-Server (such as VcXsrv / XLaunch) is running on Windows, or replace `plt.show()` with `plt.savefig('quadrotor_simulation.png', dpi=300)` to export the figure as an image.

## Usage

Run the simulation from the project folder:
```bash
python3 simulation.py
```

The script outputs two side-by-side plots:
- **3D Flight Trajectory**: Actual quadrotor path vs. planned reference path.
- **Position Tracking Over Time**: X, Y, Z positions compared against the planned trajectory.

To change the target destination or flight duration, edit `target_position` and `flight_time` in the **Simulation Setup** section of `simulation.py` (note that the Z-axis points downward, so negative Z values represent altitude gain).

## Reference

- T. Lee, M. Leok, and N. H. McClamroch, *"Geometric Tracking Control of a Quadrotor UAV on SE(3)"*, 49th IEEE Conference on Decision and Control (CDC), 2010.