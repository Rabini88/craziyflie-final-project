# Lab summary, 29 and 30 December 2026: Crazyflie Brushless system identification

Written for a Claude (or a person) who was not in the lab. It says what was measured, how far each number can be trusted, where the files are, and what is still open. All times are local (UTC+2). The experiments are defined in [`experiment_protocols.md`](simulation/system_identification/experiment_protocols.md), the scripts in [`GUIDE.md`](simulation/system_identification/scripts/GUIDE.md).

**In one paragraph:** E3 (inertia) gave usable I_xx and I_yy if the thread length is right, and only an estimate of I_zz. E4 (thrust) gave k_F and one speed line per motor from two good sweeps; a third sweep is complete, but the scale's zero drifted. E1 has only the total mass, E2 is datasheet geometry. E5 to E11 were not done. No flights were made.

## 1. Results to use

| Parameter | Value | Status |
| --- | --- | --- |
| m | 40.88 g | One value given by the team. The separate weighings were not recorded, so its uncertainty is unknown |
| L_a, ℓ, s_x = s_y | 50, 35.4, 70.7 mm | **Not measured**, from the 100 mm datasheet diagonal |
| I_xx | 2.88e-5 kg m² (± 0.07e-5) | Measured, 3 recordings, **assumes L = 430 mm** |
| I_yy | 2.98e-5 kg m² (± 0.05e-5) | Measured, 3 recordings, **assumes L = 430 mm** |
| I_zz | 4.9e-5 kg m² (± 0.4e-5) | **Estimate only**: twist and sway were mixed in all 4 recordings |
| k_F | 3.860e-8 N s²/rad² (± 0.16e-8, 95 %) | Measured, two good sweeps (n = 2, so the interval is wide) |
| c_0, c_1, all motors | 296 rad/s, 609 rad/(s V) | Measured, but R² = 0.989 because M4 differs. Prefer the lines per motor |
| f_max, τ_m, k_M, J_m, drag, x/y/z_CoG, R_p | none | Not measured |

Speed of each motor: **Ω [rad/s] = c_0 + c_1 · (PWM / 65535) · V_bat**, valid for (PWM / 65535) · V_bat = 0.93 to 3.19 V.

| Motor | c_0 [rad/s] | c_1 [rad/(s V)] |
| --- | --- | --- |
| M1 | 322.1 | 598.4 |
| M2 | 321.1 | 611.5 |
| M3 | 314.1 | 614.8 |
| M4 | 225.7 | 611.4 |

The E4 numbers, with intervals, are in [`results/CFB-A/params.json`](simulation/system_identification/results/CFB-A/params.json). **m and the inertias are not in that file**, because the lab data of E1 and E3 did not go through `analyze_e1.py` and `analyze_e3.py`. If you run the simulator with `--params`, it falls back to literature values for them, so add them yourself.

Comparison with the literature table in protocol section 2.4: k_F there is 3.7 to 4.2e-8, c_0 about 310 and c_1 about 630, I_xx 1.8 to 3.3e-5, I_yy 2.4 to 3.6e-5, I_zz 3.0 to 5.9e-5. All our values fall inside or close to these.

## 2. Where everything is

Everything is on the branch `lab-data-2026-12-29-30`. It starts from `sysid_estimation-adam` and contains `e3-inertia-data`. Paths below are inside `simulation/system_identification/`.

| Path | What |
| --- | --- |
| `data/Inerita-{xx,yy,zz}-Measurement-N.csv` | The 10 E3 recordings ("Inerita" is the file spelling). Columns `Timestamp` [ms, drone clock], `gyro.*` [deg/s], 100 Hz |
| `data/Inerita-Summary.md` | E1 to E3 in detail, one row per recording |
| `data/E4_CFB-A_<time>_<sweep>*` | 6 E4 runs, 3 complete and 3 stopped. `.json` settings and status, `_levels.csv` one row per PWM level with the scale reading, `_motors.csv` and `_imu.csv` 100 Hz |
| `data/MotorCompare_CFB-A_*` | 2 comparisons of the four motors, PWM 7000 to 30000, no scale |
| `data/raw_lab_records/` | Extra recordings, server logs of all runs, log settings. See its README |
| `results/CFB-A/` | `params.json` and `E4_fits.png` from the two good sweeps |
| `scripts/` | Lab scripts, analysis and simulator, as used in the lab. `scripts/.vscode/` holds the Run buttons |
| `scripts/analysis/e3_from_cfclient.py`, `e4_compare_sweeps.py` | Written when this summary was made, to repeat the E3 numbers and the three-way comparison of section 4 |
| `firmware_motor_guard/` | Our firmware change (automatic motor stop), the built file, build and flash steps |

Motor data columns: `pwm1..4` 0 to 65535, `n1_rpm..n4_rpm` (65535 = no value), `vbat_mV`. The `label` column marks the phases: `start` slow start, `settle`, `L1` to `L9` reading windows, `rest`.

To repeat the analysis (no drone or ROS needed, only numpy, scipy and matplotlib; `scripts/environment.yml` also has the simulator):

```bash
cd simulation/system_identification/scripts/analysis
python e3_from_cfclient.py            # add --L-xy 400 for the other thread length
python e4_compare_sweeps.py
python analyze_e4.py --config CFB-A   # rewrites results/CFB-A/params.json and the plot
```

This was run from this branch. `analyze_e4.py` gave exactly the saved `params.json`. `e3_from_cfclient.py` gave I_xx = 2.875e-5 and I_yy = 2.984e-5, within 0.3 % of the values above; the original E3 calculation was not saved as a script. `analyze_e4.py` uses only runs with `"status": "ok"`; do not change a status just to include a run.

## 3. E3, inertia (29 December)

Bifilar pendulum, I = m g d² T² / (16 π² L), with m = 40.88 g and d = 69.4 mm. L = 430 mm for x and y, 330 mm for z.

- **Thread length for x and y is the biggest open question.** It was not confirmed whether 430 mm ends at the motor mounts or at the middle of the drone. The sideways sway (period about 1.32 s) suggests about 436 mm to the middle of the drone, so about 400 mm of free thread. Then **I_xx = 3.09e-5 and I_yy = 3.20e-5**, 7.5 % higher. The ± values in section 1 do not include this.
- **The releases were too strong.** The limit is 45 deg/s; the peaks were 97 to 364 (x) and 105 to 154 (y). The period was therefore extrapolated to small swings. `Inerita-xx-Measurement-3` is the least reliable. `Inerita-yy-Measurement-2` starts with 12 s of gentle swing inside the limit and agrees with the corrected values, which supports the method.
- **I_zz:** three oscillations are mixed in every z recording, at roughly 1.05, 1.14 and 1.23 s, and the protocol says to reject such data. The twist period was estimated at 1.10 to 1.19 s from a simplified sway model using the x gyro. That model was not saved, so I_zz can't be fully repeated from here. My plain three-oscillation fit in `e3_from_cfclient.py` finds similar but less regular periods. Likely cause: at d ≈ 70 mm twist and sway take almost the same time. It is also not confirmed that the 330 mm ends at the knot; at 300 mm I_zz would be 5.4e-5.
- **Not done:** steel rod check, five releases per axis, side photo for z_CoG.

## 4. E4, thrust and motor speed (30 December)

The drone was upside down on a rig on a scale, propellers on, battery powered, thrust pushing down on the scale. All four motors got the same PWM, 9 levels from 15000 to 55000, 5 s of reading per level.

| Run (time in file name) | Result |
| --- | --- |
| `202244-09_up` | Stopped after 1 s: M2 did not start, M4 hung about 0.7 s. No level measured |
| `203101-90_up` | **Complete, ok** |
| `205202-91_down` | **Complete, ok** |
| `210652-25_up` | Stopped at the slow start: the log data had stopped coming. No level measured |
| `211152-47_up` | Stopped after 3 s: M4 much slower. No level measured |
| `211735-31_up` | **Complete, but scale drift**: status `R0 drift`, left out of `params.json` |

How the data was made, and its limits:

- **The scale readings were read from a film and typed in**, each as the average over the 5 s window. The film is not in this repository. The scale was tared to 0 with the rig on it. In the down sweep, level 1 is the strongest.
- **The third sweep's zero moved by 0.41 g** (limit 0.05 g). About 0.36 g was seen near level 7. Its readings are saved unchanged.
- **Air pressure is a nominal 1 atm (1013.25 hPa), not a barometer reading**, with 27 °C. So `rho_lab` = 1.176 kg/m³ is nominal too, and its `ci95` of 0 means nothing.
- The motor speeds are the drone's own (bidirectional DShot). They were not checked with a tachometer, nor the battery voltage with a multimeter.
- The thrust residuals are not random: 0.5 to 1.4 g below the line at most of the lower levels, and 0.7 to 1.6 g above it at the highest (two good sweeps). A second-order polynomial differs by 1.4 % at hover (limit 3 %).

| Sweeps used | k_F [N s²/rad²] | Change |
| --- | --- | --- |
| Two good sweeps (saved) | 3.860e-8 ± 0.16e-8 | |
| All three, as measured | 3.881e-8 ± 0.09e-8 | +0.5 % |
| All three, zero corrected | 3.874e-8 ± 0.06e-8 | +0.3 % |

The correction assumes the zero moved evenly to 0.36 g before level 7 and 0.41 g at the end. Even corrected, this sweep reads 0.2 to 0.9 g more than the other two. The drone had been handled before it, so the rig may have sat differently (a guess).

### Motor problems, causes unknown

- **M4 is slower than the others.** Against the mean of the other three: 12 to 18 % at PWM 7000, 9 to 11 % at 15000, 3 to 5 % at 55000. Its slope c_1 is normal and only c_0 is lower, which looks like friction, but this was not proven. The protocol's limit is 3 %. The drone is new, and a check by hand found nothing.
- **M4 got worse for a while.** In the 21:12 run it turned at about 1970 RPM at PWM 7000 (27 % slow), against about 2280 before, while M1 to M3 were unchanged. At 21:17 it was back at 2294 to 2360 RPM. The drone was handled in between, the motor was cold and looked fine. It can come back, so the M4 line holds only while M4 behaves normally.
- **M2 failed to start once** (20:22), when the command jumped from 0 to PWM 15000. All later runs start with 2 s at PWM 7000, and M2 started every time, sometimes after 0.4 s instead of 0.2 s.
- **The drone's data stopped once** (21:06), during the countdown, while the radio link itself still worked. The operator unplugged the radio only afterwards. Two one-minute tests did not repeat it. Server log: `data/raw_lab_records/crazyswarm2_logs/crazyflie_server_31817_1798657612452.log`.

## 5. The drone now runs our own firmware

Since 30 December 20:00 the drone runs Bitcraze 2026.08 plus our automatic motor stop (`motorGuard`). Before that it had the standard 2026.08, and 2024.10.2 during E3. In the direct motor mode used by E4 and E5, the standard firmware keeps the motors running when the radio, the server or the script is lost, and disarming or the emergency stop does not help. Our version switches them off after 0.5 s without a heartbeat, after 30 s, or after 4 s above PWM 56000. It was tested with turning motors at PWM 7000, including pulling out the radio: the motors stood still 0.28 s after the drone cut them. It does not cover a failed motor controller (ESC). The stop test printed its results but saved no files.

**Back to the standard firmware:** charged battery, drone on, `cfclient` closed. Download [`firmware-cf21bl-2026.10.zip`](https://github.com/bitcraze/crazyflie-release/releases/download/2026.10/firmware-cf21bl-2026.10.zip), Bitcraze's release for the **Brushless** (it contains firmware 2026.08), then:

```bash
cfloader flash firmware-cf21bl-2026.10.zip -w radio://0/80/2M/E7E7E7E7E7
```

After that the E4 and E5 scripts refuse to run the motors, on purpose. To put our version back, see [`firmware_motor_guard/README.md`](simulation/system_identification/firmware_motor_guard/README.md). After every start the drone must stand completely still for about 15 s, or the gyro and accelerometer read exactly 0.

## 6. Safety rules for running motors

These applied in the lab. Please keep them.

1. **No motor starts without a person's OK at that moment.** A Claude can't see the rig. The OK means: battery in, USB cable off, everyone clear with glasses on, rig held down, and one person at the Crazyradio.
2. Run the stop test (`s1_stop_test.py`) on every day with motors. The propellers stay on, because they could not be removed safely, so it runs at PWM 7000 only.
3. To stop: Ctrl+C in the script. If that fails, pull the Crazyradio out of the computer. The second one works **only with our firmware**. There is no battery pull cord, although the protocol asks for one.
4. Unplug the battery before touching the drone. Never reach in while something may turn.
5. Start slowly (PWM 7000) and go faster only when all four motors turn. Keep the rests between runs.
6. Do not raise the automatic limits to get past a stop. `--m4-slow` was made for one run and should not be used by default.
7. **No `max` run** until the M4 slowdown is understood.

The VS Code buttons go through `run_safely.py`, because VS Code's own Stop button kills a script before it can stop the motors. It has fixed paths from the lab computer (`~/crazyflie-e4-stop`, `~/crazyflie-sim2real`), so it needs changes elsewhere.

## 7. Open points, most useful first

1. **Thread length for I_xx and I_yy:** was 430 mm measured to the motor mounts or to the middle of the drone? And did the 330 mm for I_zz end at the knot? These need only an answer or a tape measure.
2. **I_zz:** one recording with the threads about 50 mm apart, a gentle twist of 5 to 10° and all three gyro axes, for 30 s.
3. **Third E4 sweep:** repeat it or not? It would hardly move k_F, but the protocol asks for three sweeps without drift, and it would narrow the interval. Not decided.
4. **M4:** find the cause. The 100 Hz motor logs of all runs are here for that.
5. **f_max:** needs the `max` run, see safety rule 7.
6. **E1:** five weighings, part masses, scale readings for x_CoG and y_CoG. **E2:** real distances, propeller radius, Flow deck position. z_CoG needs both, plus the side photo.
7. **E5 to E11** have not been started. E5 uses the same rig and needs only c_0 and c_1.

## 8. Good analysis to do at home

- Combine I with both thread lengths and carry the difference as uncertainty until point 1 is answered.
- Look at the shape of the thrust residuals and decide whether k_F alone is enough around hover (about 1610 rad/s per motor for 40.88 g).
- Follow M4 through all runs in the `start` phases: speed, start time and vibration in the IMU data.
- E4's IMU data at PWM 30000 to 40000 gives the sensor noise with turning motors, which the estimation team needs (protocol, E9).
- Put m, the inertias and the motor lines into the simulation, marked as provisional where section 1 says so.

`GUIDE.md` still says that the scripts have not run on the real drone. That is outdated for S0, S1 and E4; it is still true for the others.
