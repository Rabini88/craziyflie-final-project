# estimation: the Crazyflie EKF, callable from any simulator

**Owner:** Adam. **What it gives the team:** the drone's real onboard Kalman filter (the C code
from `bitcraze/crazyflie-firmware`, commit `d794c5c`), compiled into Python and wrapped so that
any of our simulators can fly on the **estimated** state instead of the true one.

Every simulator in this repo hands its controller the true state `(x, v, R, Omega)`. The
estimator returns exactly those four things, so switching a sim from truth to estimate is a
change of one line. The exact inputs, outputs, frames and units are fixed in
[`INTERFACE.md`](INTERFACE.md).

## Important: this is a passthrough to the firmware's C code, so it must be compiled once

There is **no Python re-implementation** of the filter here. The filter math is the
Crazyflie firmware's own C files (`kalman_core.c`, `mm_position.c`, `mm_pose.c`), compiled into
a Python extension module called `cffirmware` with Bitcraze's official bindings (SWIG) plus a
small patch of ours. Python only does three things around it:

1. **Feeds it data**: IMU and mocap samples (real, logged, or made by our sensor models).
2. **Runs the firmware's timing**: the 1 kHz loop from `estimator_kalman.c`, which uses FreeRTOS
   and can't run on a PC (predict every 10 ms, Q every 1 ms, updates, finalize, supervisor).
3. **Converts units and frames**: SI and z-up/z-down at the boundary; the firmware wants g and deg/s.

**You must compile it once before anything works:**

```bash
bash estimation/crazyflie_ekf/firmware/build_cffirmware.sh
```

This clones the firmware at commit `d794c5c`, applies `cffirmware_bindings.patch` (adds the
extPos update to the bindings and read access to the internal state `S` and covariance `P`;
no filter code is changed) and builds `cffirmware` into `estimation/crazyflie_ekf/firmware/build/`.
Needs git, a C compiler (Mac: `xcode-select --install`; Linux: `build-essential`), Python with
pip, and `swig`. About 2 minutes. Rebuild if you change Python version. Without it you get
`ImportError: cffirmware not found`.

## Quick start (from the repository root)

```bash
python3.12 -m venv .venv && source .venv/bin/activate      # Python 3.12: pybullet fails to build on 3.13
pip install -r estimation/requirements.txt
bash estimation/crazyflie_ekf/firmware/build_cffirmware.sh   # once, ~2 min: clones + compiles the firmware EKF

python -m estimation.examples.se3_helix_on_estimate          # team's SE(3) sim flying on the EKF
python -m estimation.examples.pybullet_on_estimate --gui     # PyBullet Crazyflie flying on the EKF
```

The build needs a C compiler (Xcode command-line tools on a Mac, `build-essential` on Linux)
and `swig`. The compiled module lands in `estimation/crazyflie_ekf/firmware/build/` (git-ignored).

## How it connects to the rest of the code

```
                     true state (x, v, R, Omega)            estimate (x, v, R, Omega)
  ┌───────────────┐ ───────────────────────────► ┌────────────────────────────┐ ──────────────► ┌──────────────┐
  │   simulator   │                               │  SimEstimator              │                 │  controller  │
  │ numpy/PyBullet│                               │   IMU model (1 kHz, LPF)   │                 │  (Lee SE(3)) │
  │               │ ◄──────────── f, M ────────── │   mocap model (100 Hz)     │                 │              │
  └───────────────┘                               │   firmware EKF (C code)    │                 └──────┬───────┘
                                                  └────────────────────────────┘                        │
                                                       ▲ also feeds navigation: x, v, R, pos_std        │
  planner (A*, RRT) ─► trajectory (min-snap) ─► desired x, v, a, yaw ──────────────────────────────────┘
```

| Team code | Frame | How it gets state today | Change to fly on the estimate |
|---|---|---|---|
| `navigation/se3_simulation.py` (Amit) | z-down | `controller.compute(t, x, v, R, Omega)` from the integrator | `SimEstimator(frame="zdown")`, pass `e.x, e.v, e.R, e.Omega`. Done in `examples/se3_helix_on_estimate.py` without touching Amit's file. |
| `navigation/kinodynamic_navigation_ruti/navigation_sim` (Ruti, PyBullet) | z-up | `getBasePositionAndOrientation`, `getBaseVelocity` | `SimEstimator(frame="zup")` between the PyBullet read and `get_control`. Same pattern in `examples/pybullet_on_estimate.py`. |
| `navigation/minimum_snap_planner/waypoint_sim.py`, `navigation/kinodynamic_navigation/kino_snap_sim.py` (Amit) | z-down physics | `solve_ivp` calls the controller inside the ODE | Needs a fixed-step loop first (an estimator runs in discrete ticks), as in the se3 example. |
| `navigation/RRT_navigation/RRT_navigation`, `simple_simulation/simple_simulation_ruti` (Ruti) | z-up / z-down | Euler loop, true state | Same one-line swap in the loop. |
| `simple_simulation/` (Sayaka, branch) | z-down | `ctrl.update(s, ref)` with a `State` | Build a `State(x=e.x, v=e.v, R=e.R, W=e.Omega)` from the estimate. |
| Navigation / planners | z-up | (none yet) | Read `x`, `v`, and `pos_std` for replanning or safety margins. To agree, see `INTERFACE.md` section 6. |

## Flow deck (optional)

If the drone carries a Flow deck, pass `use_flow=True` (default `False`). `SimEstimator` then also
makes optical flow (100 Hz) and height (40 Hz) readings from the true state and fuses them with
the firmware's own flow and height updates. It works with or without mocap:
`SimEstimator(mocap_mode="none", use_flow=True)` is Flow deck only. It assumes a flat floor at
z = 0. Feeding readings yourself: `CrazyflieEKF(use_flow=True)`, then `ekf.add_flow(dpx, dpy, dt)`
and `ekf.add_tof(distance)`. Details: [`INTERFACE.md`](INTERFACE.md).

## What is in this folder

| Path | What it is | Inputs | Outputs |
|---|---|---|---|
| `INTERFACE.md` | The contract with control and navigation: inputs, outputs, frames, units, open questions | | |
| `crazyflie_ekf/estimator.py` | `CrazyflieEKF`: the firmware EKF with SI units | IMU acc [m/s²] + gyro [rad/s] every 1 ms; mocap pos [m] (+ quat) at ~100 Hz; optional Flow deck flow [pixels] at 100 Hz and height [m] at 40 Hz; `is_flying` | `EstimatorOutput`: `x, v, q, R, Omega, a, pos_std, valid` (+ `P`) |
| `crazyflie_ekf/adapter.py` | `SimEstimator`: the plug for simulators. Makes sensor readings from truth and runs the EKF | true `x, v, R, Omega` each sim step (whole ms), `is_flying`, frame z-up or z-down, `use_flow` | `EstimatorOutput` in the sim's frame |
| `crazyflie_ekf/sensors.py` | IMU model (BMI088-like noise, firmware 80/30 Hz low-pass) mocap model (noise, rate, latency, dropouts), and the optional Flow deck v2 models: optical flow (PMW3901) and height (VL53L1x) | true state | IMU sample, mocap samples, flow and height readings |
| `crazyflie_ekf/firmware/` | `FirmwareEKF`: drives the compiled C code in the firmware's units and 1 kHz order (predict at 100 Hz, Q every 1 ms, updates, finalize, supervisor). Plus the build script and our small bindings patch | acc [g], gyro [deg/s], mocap, flow, height | firmware `state_t`, internal `S` (9) and `P` (9×9) |
| `crazyflie_ekf/rotations.py` | quaternion ↔ DCM, z-down ↔ z-up | | |
| `examples/` | Team code flying on the estimate (se3 helix, PyBullet) | | printed errors + a plot |

Tuning knobs (Q and R) use the firmware's own parameter names; the list is `firmware.PARAM_NAMES`.

## Things to know when connecting

* The default mocap R (`ext_pos_std` 1 cm) is pessimistic for a 1 mm mocap: tuning it is the next step, ideally on real flight logs.
* No IMU bias states in the firmware filter; the sensor models have no bias by default.
* `SimEstimator` holds the true state constant between sim steps and gets acceleration by finite difference of velocity unless you pass `accel_world`.
* The sensor noise levels in `ImuNoise`, `MocapNoise`, `FlowNoise` and `TofNoise` are datasheet or firmware-default guesses until we record the real drone. The Flow deck is assumed to be v2.

How the filter works, results so far, and alternative estimators: [`APPROACHES.md`](APPROACHES.md). Next steps: [`TODO.md`](TODO.md).
