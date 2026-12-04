# 3D Kinodynamic Navigation & SE(3) Control Simulation (PyBullet)

A 3D autonomous navigation and 6-DOF rigid-body flight simulation in Python using **PyBullet**, tailored for the **Crazyflie 2.1 Brushless** platform. The pipeline combines motion-primitive search, smooth 7th-order minimum-snap trajectory generation with kinodynamic feasibility scaling, and a nonlinear geometric tracking controller on $SE(3)$.

## Architecture Overview

The navigation and control pipeline is structured into three layers:

1. **Front-End Path Planner (`KinodynamicAStar3D`)**: Searches in the 6D state space (position and velocity) using discrete acceleration motion primitives and a maze-aware heuristic to find a collision-free, dynamically aware path through 3D obstacles and corridors.
2. **Back-End Trajectory Generator & Validator (`MinimumSnap3D` & `KinodynamicValidator`)**: Generates a $C^6$-continuous 7th-order minimum-snap trajectory and checks thrust, tilt angle, and speed limits (using differential flatness), automatically scaling segment durations if limits are exceeded.
3. **Geometric Tracking Controller (`GeometricControllerZUp`)**: Nonlinear coordinate-free controller on $SE(3)$ (based on Lee et al., 2010) operating in the PyBullet Z-up frame, avoiding Euler-angle gimbal lock and using feed-forward acceleration[cite: 6, 7].

## Crazyflie 2.1 Brushless Parameters

| Parameter | Symbol | Value | Units |
| :--- | :---: | :---: | :---: |
| Mass | $m$ | `0.039` | $\text{kg}$ |
| Inertia Matrix | $J$ | $\text{diag}(2.0, 2.0, 3.8) \times 10^{-5}$ | $\text{kg}\cdot\text{m}^2$ |
| Max Total Thrust | $f_{\max}$ | `0.90` (`4 x 0.225`) | $\text{N}$ |
| Control / Sim Rate | $1/dt$ | `500` (`dt = 0.002`) | $\text{Hz}$ |

## Requirements

- Python 3.8+
- `numpy`
- `matplotlib`
- `pybullet`

Install Python packages inside your virtual environment:

```bash
pip install numpy matplotlib pybullet