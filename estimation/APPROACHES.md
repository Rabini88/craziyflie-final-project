# State estimation: how the filter works, results, and alternative approaches

**Owner:** Adam. Working notes for the estimation part of the project. For connecting the
estimator to a simulator, see [`README.md`](README.md) and [`INTERFACE.md`](INTERFACE.md).

## 1. How the Crazyflie EKF works

The Crazyflie EKF (Mueller, Hamer & D'Andrea, ICRA 2015; Mueller, Hehn & D'Andrea, JGCD 2016) is
an error-state extended Kalman filter with 9 states: position (world frame), velocity (body
frame) and a small attitude error. The attitude itself is a quaternion kept outside the state.

* **Predict** (every 10 ms) with the IMU as an *input*: the gyro rotates the attitude; in flight
  only the z accelerometer (thrust direction) drives the velocity.
* **Process noise Q** is added every 1 ms.
* **Updates**: mocap arrives as scalar measurements. extPos gives x, y, z. extPose adds three
  attitude-error measurements, which is why extPose fixes yaw immediately.
* **Finalize** folds the attitude error into the quaternion and resets it to zero.
* Angular rate is not estimated: the controllers use the filtered gyro directly.

## 2. Why the current module calls the firmware's C code

The module in `crazyflie_ekf/` is a passthrough to the firmware's own C code rather than a Python
translation:

| | Passthrough to C (current) | Translate to Python |
|---|---|---|
| Matches the drone | Exactly: same code, same float32 math, same defaults | Only as well as the translation; small slips (a sign, an index, float64 vs float32) are easy to make and hard to spot |
| What we tune carries to flight | Yes, the param names map one-to-one (`kalman.pNAcc_xy`, `locSrv.extPosStdDev`, ...) | Only if the translation is exact |
| Firmware updates | Rebuild at a new commit | Re-translate by hand |
| Replay of real flight logs | Reproduces the onboard estimate | Approximate |
| Speed | Fast (C) | Slower, fine for offline use |
| Set-up | One-time compile (C compiler + swig) | `pip install numpy` only |
| Changing the filter | Edit C and rebuild | Easy to edit and experiment |

For characterising and tuning the onboard EKF, matching the drone exactly matters most. For
alternatives that change the filter's structure, a Python version is easier (section 4); it
should be checked against the C module on the same data.

## 3. Results so far (simulation)

| Run | Estimate error (RMS) | Notes |
|---|---|---|
| Crazyflie figure-8, firmware EKF + firmware controller (`experiments/run_sim.py`) | 2.3 mm, 1.0 cm/s, 0.1° tilt | firmware default Q, R |
| PyBullet Crazyflie, 1 m square, flying on the estimate (`examples/pybullet_on_estimate.py`) | 1.3 mm | tracking the same on truth and on the estimate (99 vs 99 mm; simple controller without feed-forward) |
| Team SE(3) helix, 4.34 kg Lee drone (`examples/se3_helix_on_estimate.py`) | 9.4 mm | tracking 0.7 mm on truth → 24.5 mm on the estimate; untuned R |
| IMU predict vs thrust-model predict, 12 % model error (`experiments/compare.py`) | 3.2 mm vs 37 mm | why the firmware predicts with the accelerometer |
| 1 s mocap outage, 12 % model error | 15 mm (IMU) vs 1.0 m (model) drift | |
| extPos with a 30° initial yaw error | yaw stays wrong until the drone accelerates sideways | extPose corrects it in under 1 s |
| Filter consistency, default R | 100 % of errors inside 3σ | the filter is pessimistic: R = 1 cm vs ~1 mm mocap |

Full tables: `experiments/results/compare_results.md`.

## 4. Alternative approaches

| Approach | What it changes | Python rewrite needed? |
|---|---|---|
| Tune Q and R | Measure mocap noise at rest for R, IMU noise (Allan variance) for Q, then tune on flight logs with `experiments/replay.py` | No: parameters of the C module |
| extPos vs extPose | Which mocap measurement is fused | No: already a switch |
| Model-based predict | Predict with commanded thrust / mass instead of the measured acc.z | No: only the predict *input* changes (`run_sim.py --predict model`) |
| Adaptive R or Q | Adjust R/Q during flight from the innovations | Partly: a Python wrapper can change the C module's parameters between steps |
| Thrust-scale or acceleration-bias state | A 10th state that learns a constant thrust/model error, so model-based predict stops drifting | **Yes**: the C state size is fixed at 9 |
| Gyro and accelerometer bias states | Estimate IMU biases online instead of calibrating at rest | **Yes** |
| Mocap latency compensation | Fuse a delayed mocap sample at the time it was taken | **Yes** (the firmware applies it on arrival) |
| Error-state UKF | Unscented instead of linearised covariance propagation (Kefferpütz 2022) | In the firmware (`estimator_ukf.c`) but not in the bindings: extend the bindings, or write in Python |
| Complementary filter | The firmware's simpler default estimator, no mocap position | No (in the firmware), useful as a baseline |
| Off-board ground truth | Offline smoother (e.g. forward EKF + backward RTS pass) over logged IMU + mocap, as the reference to judge the onboard estimate | **Yes**: new offline code |

For each "Yes" row, the plan is a small Python filter that, with the extra feature switched off,
reproduces the C module's output on the same data. Only then is the feature switched on.
