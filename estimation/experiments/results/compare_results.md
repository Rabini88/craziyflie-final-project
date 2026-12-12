# Firmware EKF experiments

All runs: firmware `kalman_core.c` EKF + firmware `controller_lee.c`, closed loop (the controller flies on the EKF's estimate), figure-8 at 1 m, mocap 100 Hz, firmware default Q and R. Errors are EKF estimate minus truth, after takeoff.

## A. Perfect model, nominal IMU noise

The motor model knows the true mass and thrust; only the motor lag differs from the commands.

| mocap | predict | pos RMSE [mm] | vel RMSE [cm/s] | tilt RMSE [deg] | yaw RMSE [deg] | tracking RMSE [mm] | inside 3 sigma |
|---|---|---|---|---|---|---|---|
| extpos | imu | 2.13 | 1.07 | 0.133 | 0.053 | 27.5 | 100 % |
| extpos | model | 2.15 | 1.05 | 0.133 | 0.055 | 27.5 | 100 % |
| extpos | model_full | 10.65 | 7.46 | 1.627 | 1.190 | 98.4 | 71 % |
| extpose | imu | 2.29 | 1.03 | 0.101 | 0.033 | 28.5 | 100 % |
| extpose | model | 2.30 | 1.02 | 0.101 | 0.033 | 28.6 | 100 % |
| extpose | model_full | 2.47 | 1.24 | 0.414 | 0.099 | 34.5 | 100 % |

## B. Model mismatch + prop vibration

The motor model has mass 5 % too high and thrust coefficient 8 % too low (e.g. battery sag), so it predicts about 12 % less acceleration than the drone really gets. IMU noise raised to 0.15 g / 2 deg/s to mimic prop vibration.

| mocap | predict | pos RMSE [mm] | vel RMSE [cm/s] | tilt RMSE [deg] | yaw RMSE [deg] | tracking RMSE [mm] | inside 3 sigma |
|---|---|---|---|---|---|---|---|
| extpos | imu | 3.21 | 2.58 | 0.203 | 0.116 | 29.3 | 100 % |
| extpos | model | 37.30 | 30.25 | 0.365 | 0.491 | 207.2 | 64 % |
| extpos | model_full | 65.35 | 49.33 | 8.724 | 4.587 | 525.0 | 20 % |
| extpose | imu | 3.23 | 2.48 | 0.105 | 0.036 | 29.6 | 100 % |
| extpose | model | 37.34 | 30.26 | 0.105 | 0.036 | 207.4 | 59 % |
| extpose | model_full | 38.03 | 30.85 | 2.397 | 0.138 | 224.5 | 57 % |

## C. 1 s mocap outage (t = 8 to 9 s, extPose)

| model | predict | max pos error in outage [mm] | max vel error in outage [cm/s] |
|---|---|---|---|
| perfect | imu | 14.8 | 3.6 |
| mismatch | imu | 14.8 | 3.6 |
| perfect | model | 14.3 | 3.5 |
| mismatch | model | 1016.7 | 169.6 |

![outage](C_dropout.png)

## D. Initial yaw error of 30 deg

| mocap | yaw error at t=1 s (still on ground) | at t=3 s (hover) | at t=8 s (figure-8) | final |
|---|---|---|---|---|
| extpos | 30.0 | 30.1 | 25.2 | 0.36 |
| extpose | 0.4 | 0.0 | 0.0 | 0.10 |

![yaw](D_yaw_init.png)

![A/extpose/imu](A_extpose_imu.png)
![A/extpos/imu](A_extpos_imu.png)
![B/extpose/model](B_extpose_model.png)
![A/extpose/model_full](A_extpose_model_full.png)
