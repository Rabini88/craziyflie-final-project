# Data the estimation team needs from the lab

This file lists every recording the state estimator needs, which experiment provides it, and where it is used in the estimation code. It is meant for anyone planning or running lab days, so our needs can be covered alongside the system identification runs in `simulation/system_identification/experiment_protocols.md`.

We fly with the **Flow deck**, so the Flow deck data below is required, not optional. We have **no microSD card deck**, so everything is logged over the radio at up to 100 Hz (see "Logging over the radio only" below).

## How the data is used

The estimator uses lab data in four places:

| Use | What it is | Where in the code |
| --- | --- | --- |
| **Sensor simulation** | Makes the simulated sensors noisy, biased, late and patchy, as the real ones are | `crazyflie_ekf/sensors.py`: `ImuNoise`, `MocapNoise`, and the Flow deck models `FlowNoise`, `TofNoise` |
| **Filter settings (R)** | How noisy the filter thinks each measurement is | `CrazyflieEKF(ext_pos_std=..., ext_quat_std=...)`, and on the drone `locSrv.extPosStdDev`, `locSrv.extQuatStdDev`, `flowdeck.flowStdFixed` |
| **Filter settings (Q)** | How much the filter trusts its own prediction. There is no sensor that measures this directly: we start from IMU noise and tune by replaying real flights | `CrazyflieEKF(params={"procNoiseAcc_xy": ...})`, on the drone `kalman.pNAcc_xy`, `pNAcc_z`, `mNGyro_rollpitch`, `mNGyro_yaw`, `pNVel`, `pNPos`, `pNAtt` |
| **Running on a PC** | The filter will later run on a computer connected to the drone over the radio, so we need the radio link's rate, delay and loss as the PC sees them | Planned PC-side filter |

Replaying a flight means feeding the logged IMU, mocap and flow readings through our filter offline and comparing its estimate with the mocap recording (the ground truth). That is how Q is tuned and how the whole filter is checked.

## What we need, by lab session

The next lab day has no mocap. A later session in Andy's lab has mocap.

### Lab day without mocap

| Data | Logged as | Experiment | Gives | Used for |
| --- | --- | --- | --- | --- |
| IMU at rest, 30 min | `gyro.*`, `acc.*` | E9 | Gyro and accelerometer noise and bias per axis (12 values), and how much the bias drifts | Sensor simulation (`ImuNoise.gyro_std`, `acc_std`, `gyro_bias`, `acc_bias`) |
| IMU with motors spinning | `gyro.*`, `acc.*` during the thrust and step runs | E4, E5 | Vibration noise near hover | Starting values for Q: `procNoiseAcc_z`, `measNoiseGyro_rollpitch`, `measNoiseGyro_yaw` |
| Flow deck position | Ruler, typed in | E2 | Where the flow sensor sits (x, y, z) | Sensor simulation (`FlowNoise.deck_pos`), drone `flowdeck.flowdeckPos_*` |
| Flow deck held still at known heights | `motion.deltaX/Y`, `motion.squal`, `motion.outlierCount`, `range.zrange` | E10 part A | Height sensor noise, bias and rate; flow noise and rate | Sensor simulation (`TofNoise`, `FlowNoise.flow_std`, `rate_hz`), R for flow (`flowdeck.flowStdFixed`) |
| Flow over a plain floor | Same | E10 part A | When flow drops out, and how that relates to surface quality | Sensor simulation (`FlowModel.dropout`) |
| Flow deck in flight | Same, in the yaw flights | E6 | Flow and height rate and dropouts in real flight | Sensor simulation |
| Radio link | Every logged topic with `pc_rx_s` (PC receive time) next to the drone's timestamp | Any radio run (E6, E9) | Rate, delay, jitter and packet loss | PC-side filter design |

### Andy's lab, with mocap

| Data | Logged as | Experiment | Gives | Used for |
| --- | --- | --- | --- | --- |
| Mocap with the drone still | Mocap recording on the PC, and the pose the drone receives (`locSrv.*`) | E11 | Mocap position and attitude noise per axis, rate, dropouts | Sensor simulation (`MocapNoise`, `MocapModel.dropout`), R (`ext_pos_std`, `ext_quat_std`) |
| Sharp moves by hand | Gyro and received pose | E11 | Delay from the camera to the drone | Sensor simulation (`MocapNoise.latency_ms`) |
| Flow deck against mocap | Flow group plus mocap | E10 part B, and the E7 and E8 flights | Flow scale (pixels per m/s at a given height), flow noise against surface quality in flight, height bias | Sensor simulation (`FlowNoise.scale`, `TofNoise.bias`) |
| Logged flights | IMU, flow group, onboard estimate, motors, and the mocap recording | E8 with the extra logging, flown twice | Everything needed to replay the flight through our filter | Tuning all 7 Q values, checking the whole filter |
| Mocap on the PC | The mocap recording's own timestamps | E8 | Rate and gaps of mocap as the PC gets it | PC-side filter design |

### Minimum experiments with mocap

Three short items cover everything above that needs mocap. All three are written into the draft protocol.

1. **E11, drone still, then sharp moves (about 10 min, motors off).** Put the drone on a table in the mocap volume for 2 minutes at the centre and 2 minutes near an edge. Then hold it and make 10 sharp yaw twists and 10 sharp roll twists. Gives mocap noise, rate, dropouts, R and latency. It can run while the arena is being set up.
2. **E10 part B, Flow deck against mocap (about 10 min, motors off).** Known heights and slow steady passes by hand. Gives flow scale and height bias.
3. **E8 estimation flight, flown twice (about 2.5 min each, Flow deck fitted).** `e8_validation.py --test estimation`: hover 60 s, smooth steps out and back (0.5 m in x, 0.3 m in y, 0.5 m in z), a slow 90° yaw turn, and slow passes at 1.0 m and 0.5 m height. Tune Q on the first flight and check it on the second. About 5 extra minutes of arena time.

## Logging requirements

The system identification scripts log over the radio at 100 Hz. For our needs, they also have to record:

- **Flow group** in every run with the Flow deck: `motion.deltaX`, `motion.deltaY`, `motion.squal` (surface quality), `motion.outlierCount`, `range.zrange`.
- **Received pose** (`locSrv.x/y/z`, `locSrv.qx/qy/qz/qw`) in E11 only, for the latency. In flights it is left out to save radio bandwidth.
- **The mocap recording** on the PC, separate from the drone: `ros2 bag record /poses` in a third terminal, or the mocap system's own recording. The onboard estimate cannot be its own ground truth.
- **The PC receive time** of every packet, next to the drone's timestamp.
- **The IMU** during E4 and E5, not only the motors.
- **The same drone configuration** in every experiment: battery, Flow deck, marker deck, guards. Moving a deck changes the IMU bias, and adding one changes the mass and inertia.

## Logging over the radio only

We have no microSD card deck, so all data comes over the radio as 100 Hz samples, timestamped by the drone's clock. What this changes:

| Measurement | Effect | How we work around it |
| --- | --- | --- |
| IMU noise, bias and bias drift | None. A std, a mean and a slow drift don't need more than 100 Hz | - |
| Mocap noise, rate, dropouts | None. They come from the PC's mocap recording | - |
| Mocap latency | One sample is 10 ms, so a single move can't be timed better than about ±5 ms | Cross-correlation over 20 sharp moves, refined between samples, resolves a few ms. The received pose is logged only in E11, with the motors off, so the link is quiet |
| Filter replay and Q tuning | The drone's filter uses the average of about 10 IMU samples per 100 Hz step. Over the radio we get one sample per 10 ms, not that average, so a replay won't exactly match the onboard estimate. The mocap samples are taken from the PC recording, shifted by the latency from E11, not the exact samples the drone used | Compare the replay with the logged onboard estimate to see how big the gap is. For the PC-side filter this is no loss at all: 100 Hz radio samples are exactly what it will get |
| Flow and height rate and dropouts | Flow readings (about 100 Hz) and log samples (100 Hz) are not in step, so some readings are repeated or missed in the log. Counting readings per second is approximate | Use `motion.outlierCount` and `motion.squal` to find real dropouts, and long gaps (over 30 ms) rather than single missing readings |
| Motor time constant (their E5) | Only about 5 samples per time constant | Their 80 repeated steps per motor make up for it (as their protocol already says) |

**Radio budget and the benchmark.** Each topic at 100 Hz is 100 packets a second from the drone, and in the arena the mocap poses go up the same link. The drone's own EKF output is our benchmark. It is already logged at 100 Hz in every flight as `att` and `posvel` (`stateEstimate.*`), which the flight scripts also use for their safety checks, so nothing new is added for it. Planned topics: bench runs 2 (motors, IMU); flights 5 (motors, IMU, `att`, `posvel`, flow), in the arena plus mocap going up; E10 3 (motors, IMU, flow); E11 4 (motors, IMU, and the two received pose topics, motors off). So one flight per run should carry everything. No published packet-rate limit for the Crazyradio link was found, so this is checked on the first lab day from the lost-sample percentage the scripts print. **The IMU, flow, mocap and onboard estimate must always come from the same flight**, because the benchmark compares our filter with the drone's on the same data. If more than about 2 % is lost: first slow `motors` to 50 Hz, then `att` and `posvel` to 50 Hz. Keep `imu` and `flow` at 100 Hz. Later, only if there is room: the compressed estimate `stateEstimateZ` and the filter's variances (`kalman.varX/Y/Z`, `varD0/1/2`); the variances could go in a repeated flight, since they are not compared sample by sample. Details: protocol section 3.3.

## What does not need data

Some filter settings are chosen, not measured: the starting uncertainty (P0), the start position and yaw, `mocap_mode` (extpose or extpos), the frame convention (z up or z down), and the use of the Flow deck. The firmware computes the height sensor's R itself from each reading. E10 only checks that its model fits.
