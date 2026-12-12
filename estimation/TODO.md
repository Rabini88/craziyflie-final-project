# Estimation: next steps

**Owner:** Adam. Timeline from the advisor meeting on 12 Dec 2026: full PyBullet sim in 3 weeks,
Crazyswarm with all algorithms done in 4 weeks, system identification over the next 2 weeks.

## Now (before the next meeting)

- [ ] Get `estimation/` into main: open a PR, get a teammate's review, merge.
- [ ] Agree the estimator outputs with the navigation team: go through the open questions in
      [`INTERFACE.md`](INTERFACE.md) section 6 (frame, attitude format, rate, uncertainty,
      acceleration, what to do when the estimate isn't valid) and update the file.

## System identification (whole team, next 2 weeks)

Estimation's part is the **sensors and the filter's noise settings**; the vehicle parameters are
shared with the simulation team. Write each as an experiment protocol: setup, what to log, how
long, how to compute the number.

- [ ] **Mocap noise (R).** Drone still on the floor, stream mocap for ~60 s. Std of position and
      attitude → `MocapNoise.pos_std/att_std` and the filter's `ext_pos_std/ext_quat_std`.
- [ ] **Mocap rate and latency.** Measure the real streaming rate and delay to the drone
      → `MocapNoise.rate_hz/latency_ms`.
- [ ] **IMU noise at rest.** Log gyro and accelerometer at 1 kHz on the uSD deck for a few
      minutes, drone still. Std and Allan variance → `ImuNoise`, and a starting point for Q.
- [ ] **IMU noise with props spinning.** Same, motors on, drone held or tethered: prop vibration
      dominates in flight → in-flight `ImuNoise`.
- [ ] **Gyro/accelerometer bias.** From the same logs: how much bias is left after the driver's
      at-rest calibration, and whether it drifts → decides whether bias states are worth adding.
- [ ] **Vehicle parameters (with the sim team).** Mass, inertia, thrust and torque coefficients,
      motor time constant for the Brushless, using the paper Leeor is sending. Today the team
      uses three different masses (27, 39, 44 g); settle on one set in one shared file.

## Tuning and characterising the onboard EKF

- [ ] Set up uSD-card logging of every EKF input (`estAcceleration`, `estGyroscope`,
      `estPosition`/`estPose`) plus the onboard `stateEstimate`.
- [ ] Replay real logs with `experiments/replay.py` and check it reproduces the onboard estimate.
- [ ] Tune Q and R on those logs: about 99.7 % of errors inside the filter's own 3σ.
- [ ] Characterise the onboard estimate against mocap on real flights, extPos vs extPose.
- [ ] Build the off-board ground-truth estimate (offline smoother over IMU + mocap) as the
      reference for the above.

## Full simulation (3 weeks)

- [ ] Plug `SimEstimator` into the team's main PyBullet sim (Ruti's maze sim or Nadav's, once it's
      in the repo) so the controller flies on the estimate.
- [ ] Use the system-ID numbers in the sensor models.
- [ ] Mocap dropout and latency scenarios in the full sim.

## Alternatives (see [`APPROACHES.md`](APPROACHES.md))

- [ ] Pick one or two alternatives to try, e.g. a thrust-scale or bias state. These need a
      Python version of the filter, first checked against the C module on the same data.

## Crazyswarm (4 weeks)

- [ ] Fly the onboard EKF with extPose through Crazyswarm2 using the tuned Q and R.
- [ ] Log the flights and compare with the simulation.
