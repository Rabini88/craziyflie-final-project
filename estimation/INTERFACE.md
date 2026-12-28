# State estimator interface (Kalman filter)

**Owner:** Adam (estimation). **Status:** draft for team review, 2026-12-12. Implemented in `estimation/crazyflie_ekf/`.
**Consumers:** controller (`control/`), navigation (`navigation/`), logging/plots.

This file fixes what goes **into** the state estimator and what comes **out** of it, so the
simulation, controller and navigation teams can plug into it without reading its internals.
The estimator is the **real Crazyflie onboard EKF** (`kalman_core.c`, error-state EKF after
Mueller et al. 2015/2017), compiled from `bitcraze/crazyflie-firmware` into Python. The same
filter runs on the drone, so what we tune in simulation carries over to flight.

```
                 ┌──────────────────────────────┐
 IMU  1 kHz ───► │                              │ ──► EstimatorOutput  (1 kHz, latest)
 mocap 100 Hz ─► │   Crazyflie EKF (firmware)   │       x, v, q / R, Omega, cov
 is_flying ────► │                              │         ├─► controller (500 Hz)
                 └──────────────────────────────┘         └─► navigation / planner
```

## 1. Conventions (follow the repo norms)

| Item | Convention |
|---|---|
| Units | SI at the interface: m, m/s, rad, rad/s, m/s², s |
| World frame `W` | **z-up**, fixed to the mocap origin (same as the firmware and PyBullet). Gravity = −9.81 m/s² along z. |
| Body frame `B` | **forward-left-up (FLU)**, origin at the centre of mass (Crazyflie firmware convention) |
| Attitude | unit quaternion `q = (x, y, z, w)`, rotates body → world; `R` (3×3 DCM, body → world) offered too |
| Euler angles | not part of the interface (display only, per repo norms) |
| Time | seconds since start of run, `float`; the estimator ticks every 1 ms |

Teams working z-down (Lee 2010 convention, e.g. `simple_simulation`) convert at their boundary
with `P = diag(1, −1, −1)`: `x_up = P x`, `v_up = P v`, `R_up = P R P`, `Ω_up = P Ω`.

## 2. Inputs

| Input | Content | Units / frame | Rate | Source in sim | Source on drone |
|---|---|---|---|---|---|
| `imu.acc` | specific force (what an accelerometer feels, **not** gravity-removed) | m/s², body FLU | 1 kHz | IMU model on the true state | BMI088 accelerometer |
| `imu.gyro` | angular rate | rad/s, body FLU | 1 kHz | IMU model on the true state | BMI088 gyroscope |
| `mocap.pos` | marker-body position | m, world | 100 Hz (configurable) | true position + noise (+ optional latency/outage) | Vicon/OptiTrack via `extPos`/`extPose` |
| `mocap.quat` | marker-body attitude (only in **extPose** mode) | quaternion (x, y, z, w), body → world | 100 Hz | true attitude + noise | `extPose` |
| `flow` (optional) | optical flow: pixels moved in x and y since the last reading, and dt | pixels, s | 100 Hz | true body velocity, height and rate + noise | Flow deck v2 (PMW3901) |
| `tof` (optional) | distance to the floor along body z | m | 40 Hz | true height and tilt + noise | Flow deck v2 (VL53L1x) |
| `is_flying` | true once any motor is above idle | bool | 1 kHz | motor command > 0 | firmware supervisor |

Notes:
* Internally the firmware wants acc in g and gyro in deg/s. The Python wrapper converts, so
  everyone outside the estimator stays in SI.
* The IMU samples are expected **after** the firmware's low-pass filters (gyro 80 Hz, acc 30 Hz),
  as on the real drone. The sim's IMU model applies them.
* While flying, the EKF uses only `acc.z` (along the thrust axis) plus the full gyro. That is
  firmware behaviour, not a bug.
* The Flow deck is optional: `use_flow=True` (default `False`). It can be used with any mocap
  mode, or alone with `mocap_mode="none"`. Flow gives velocity and height, not absolute x/y, so
  with the Flow deck alone the x/y position and yaw drift slowly. The sim assumes a flat floor at
  z = 0, and the filter uses the firmware's default deck position (at the centre of mass).
* Mocap mode is a setting: `extpos` (position only) or `extpose` (position + attitude).
  extPose is the recommended default: it corrects yaw immediately, while extPos leaves an initial
  yaw error uncorrected until the drone accelerates sideways.

### Tuning parameters (the Q and R knobs)

| Name | Firmware param | Default | Meaning |
|---|---|---|---|
| `ext_pos_std` | `locSrv.extPosStdDev` | 0.01 m | R: mocap position noise std |
| `ext_quat_std` | `locSrv.extQuatStdDev` | 4.5e-3 rad | R: mocap attitude noise std |
| `flow_std` | `flowdeck.flowStdFixed` | 2.0 pixels | R: Flow deck flow noise std (Flow deck only) |
| `procNoiseAcc_xy` | `kalman.pNAcc_xy` | 0.5 | Q: horizontal acceleration noise |
| `procNoiseAcc_z` | `kalman.pNAcc_z` | 1.0 | Q: vertical acceleration noise |
| `measNoiseGyro_rollpitch` / `_yaw` | `kalman.mNGyro_rollpitch` / `_yaw` | 0.1 | Q: gyro noise |

## 3. Outputs: `EstimatorOutput`

This is exactly the `(x, v, R, Omega)` tuple every controller in the repo already takes
(`GeometricController.compute(t, x, v, R, Omega)`, `GeometricControllerZUp.get_control(x, v, R, Omega, ...)`),
so swapping ground truth for the estimate is a one-line change.

| Field | Shape | Units / frame | Meaning |
|---|---|---|---|
| `t` | scalar | s | time of this estimate |
| `x` | (3,) | m, world | position of the centre of mass |
| `v` | (3,) | m/s, **world** | velocity (the EKF stores it in body frame and rotates it out) |
| `q` | (4,) | (x, y, z, w), body → world | attitude |
| `R` | (3, 3) | body → world DCM | same attitude as `q`, for convenience |
| `Omega` | (3,) | rad/s, body | angular rate. **Not estimated by the EKF**: it is the low-pass-filtered gyro, the same signal the firmware controllers use (`controller_lee.c`) |
| `a` | (3,) | m/s², world, gravity removed | acceleration (optional; firmware `state.acc`) |
| `P` | (9, 9) | SI | covariance of the EKF error state `[x(3), v_body(3), attitude error(3)]` (only with `with_covariance=True`) |
| `pos_std` | (3,) | m | √diag of the position block of `P`: a quick "how sure am I" for navigation (optional) |
| `valid` | bool | | False until the first mocap sample (or, with the Flow deck, the first height reading) has been fused, and right after a supervisor reset |

Update rate: the estimate is refreshed every 1 ms; the prediction step runs at 100 Hz and mocap
corrections are applied as they arrive. Consumers read the latest value at their own rate.

## 4. Usage

Two ways in, both in `estimation/crazyflie_ekf/` (see `estimation/README.md`):

**From a simulator** (it makes the IMU and mocap readings from the true state for you):

```python
from estimation.crazyflie_ekf import SimEstimator

est = SimEstimator(frame="zup", mocap_mode="extpose")    # frame="zdown" for Lee-convention sims
# inside the sim loop, every step (a whole number of milliseconds):
e = est.update(t, x, v, R, Omega, is_flying=True)        # true state in
f, M = controller(e.x, e.v, e.R, e.Omega, ...)          # estimate out
```

**From real or logged sensor data** (you supply the IMU and mocap samples):

```python
from estimation.crazyflie_ekf import CrazyflieEKF

ekf = CrazyflieEKF(mocap_mode="extpose")
# every 1 ms:
ekf.add_imu(acc_mps2, gyro_rps)            # SI, body frame
ekf.add_mocap(pos_m, quat_xyzw)            # whenever a mocap sample arrives
e = ekf.step(is_flying)                    # -> EstimatorOutput
```

## 5. Assumptions and limits

* No IMU bias states: the gyro bias is removed at rest by the driver; residual biases show up as
  slow errors that mocap corrects.
* No motor/thrust model inside the filter (IMU-driven predict). A model-driven predict was tested
  and is worse when the model is off by ~10 % (37 mm vs 3 mm error).
* During a mocap outage the estimate drifts (about 15 mm in 1 s in sim).
* The supervisor resets the filter if |x| > 100 m or |v| > 10 m/s.

## 6. Open questions for the navigation and control teams

1. **Frame:** is everyone OK with z-up world / FLU body at this interface? (`simple_simulation`
   and `navigation/se3_simulation.py` are z-down today.)
2. **Attitude format:** quaternion (repo norm) plus `R` for convenience, or only one of them?
3. **Rate:** does navigation need the estimate every 1 ms, or only at the planner rate (e.g. 50 Hz)?
4. **Uncertainty:** does the planner want `P` / `pos_std` (e.g. to inflate obstacle margins), or
   just the state?
5. **Acceleration:** does navigation need estimated acceleration (for min-snap replanning from the
   current state), or are position and velocity enough?
6. **Validity:** what should navigation do when `valid` is False or mocap drops out (hold, land)?
7. **Body point:** mocap tracks the marker centre; is it close enough to the centre of mass, or do we
   need an offset parameter?
