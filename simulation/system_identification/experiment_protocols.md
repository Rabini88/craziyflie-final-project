# System Identification of the Crazyflie Brushless: System Definition and Experiment Protocols

**Status:** draft v3, for discussion with the advisor and the team.

**Goal:** define the model of the Crazyflie Brushless (CFB) that all our simulators use, list every parameter in it that we do not know yet, and give a step-by-step protocol for measuring each one.

> [!IMPORTANT]
> **Proposed additions from the estimation team (draft, 28.12.2026, Adam).** Not agreed yet. The estimation filter needs a few more things recorded during these experiments, and one new short experiment for the Flow deck, which we now fly with. Most items only add logging and change nothing about how an experiment is run. Two do change a run: E8 gets one extra flight (`--test estimation`) and E9 runs 30 minutes instead of 10. The script changes are in a separate patch against `sysid-scripts-nadav`. Changes:
> 1. Section 3.3: more things to log (flow, surface quality and height readings, a separate mocap recording, the PC receive time of each packet, and in E11 the mocap pose the drone receives).
> 2. E2: also measure where the Flow deck sensor sits.
> 3. E4 and E5: also log the IMU (vibration noise with the motors spinning).
> 4. E6: also log the flow and height readings.
> 5. E7 and E8: also record mocap and the Flow deck readings, as ground truth for tuning the filter and checking the flow model.
> 6. E9: 30 minutes instead of 10, to see the bias drift. The motors-on part now comes from the E4 and E5 IMU logs.
> 7. New **E10, Flow deck sensors**: part A on the bench without mocap (about 20 min), part B on the flight day with mocap (about 10 min).
> 8. New **E11, Mocap noise and latency**: on the flight day, motors off, about 10 min.
> 9. We have no microSD deck, so everything is logged over the radio. Section 3.3 has a radio budget.
> 10. The drone's own estimate (`att` and `posvel`, already logged for the safety checks) is kept as the benchmark for our filter, in the same flight as the IMU, flow and mocap. One flight per run should carry everything (section 3.3).
>
> Why each item is needed is explained in `estimation/DATA_NEEDS.md`.

> [!NOTE]
> **Merged protocol (22.12.2026).** This document combines our first draft with the team's second protocol draft (*CFB System Identification Protocol*). From the second draft we took the firmware details for logging and commanding the motors, the scale-based rigs that need no load cell, the lab preparation, safety and uncertainty rules, and the detailed procedures and data analysis of Experiments 1 to 6, with its figures. From our first draft we kept the system definition, the comparison with the literature, the low-budget alternatives, and the experiments on drag, validation flights and sensor noise. The experiments were renumbered (see the table below).
>
> | New | Old (our first draft) |
> | --- | --- |
> | E1 Mass and center of mass | E0 (part) |
> | E2 Geometry | E0 (part) |
> | E3 Moments of inertia | E1 |
> | E4 Thrust and motor speed map | E2 |
> | E5 Motor time constant | E3 |
> | E6 Yaw torque and rotor inertia | E2 (part) |
> | E7 Aerodynamic drag | E4 |
> | E8 Validation flights | E5 |
> | E9 Sensor noise | E6 |

**Main sources:**
- Förster 2015[^1]: the same kind of work for the older, brushed Crazyflie. We follow many of its methods.
- Gräfe et al. 2026[^2]: already identifies several CFB parameters. Code: [CrazyflieBrushJAX](https://github.com/Data-Science-in-Mechanical-Engineering/CrazyflieBrushJAX).
- Two more published CFB parameter sets for comparison: Crazyflow / drone-models[^3] and Busetto et al. 2025[^4].
- The Bitcraze firmware[^5] [^6] and the product page[^7], for commands, logging and nominal values.

**Abbreviations:**
1. CFB - Crazyflie Brushless.
2. CoG - center of gravity (center of mass).
3. DShot - the digital protocol between the flight controller and the ESCs. With bidirectional DShot the ESC also reports the motor speed back.
4. ESC - electronic speed controller, the small board that drives each brushless motor.
5. FFT - fast Fourier transform.
6. IMU - inertial measurement unit: gyroscope and accelerometer.
7. Mocap - motion capture: cameras that track the drone's position and attitude.
8. ODE - ordinary differential equation. Our simple simulation solves the model as an ODE.
9. PMMA - acrylic (plexiglass).
10. PWM - the motor command, an integer from 0 to 65535.
11. T/W - thrust-to-weight ratio.

---

## 1. Summary

In total we need to identify 13 parameters, divided into three groups. Some of them are a few numbers, for example the inertia about the three axes, so counted one number at a time there are 22:

- **Body of the CFB (E1, E2, E3)** - 13 numbers: mass $m$, center of mass offset $x_{CoG}, y_{CoG}, z_{CoG}$, arm length $L_a$, lever arm $\ell$, propeller radius $R_p$, inertia $I_{xx}, I_{yy}, I_{zz}$, and the products of inertia $I_{xy}, I_{xz}, I_{yz}$ (usually negligible).
- **Motors (E4, E5, E6)** - 7 numbers: motor speed map $c_0, c_1$ (includes the battery voltage effect), thrust coefficient $k_F$, yaw torque coefficient $k_M$, maximum thrust per motor $f_{max}$, motor time constant $\tau_m$, and rotor inertia $J_m$.
- **Air (E7)** - 2 numbers: drag coefficients $K_{D_\perp}$ (horizontal) and $K_{D_\parallel}$ (vertical).

The most important for the controller are $m$, the inertia, the thrust coefficient and the motor time constant $\tau_m$. In our ODE simulation, raising $\tau_m$ from 50 ms to 80 ms already made the attitude loop unstable with the current gains.

E8 to E11 do not add new model parameters: E8 checks the whole model in flight, and E9, E10 and E11 measure sensor noise for the estimation team.

| # | Experiment | Parameters | Where | Main equipment | Lab time | Priority |
| --- | --- | --- | --- | --- | --- | --- |
| E1 | Mass and center of mass | $m$, $x_{CoG}$, $y_{CoG}$ | Lab bench | Scale (0.01 g), block, spirit level | 30 min | High |
| E2 | Geometry | $L_a$, $\ell$, $R_p$ | Lab bench | Calipers | 30 min | High |
| E3 | Moments of inertia (bifilar pendulum) | $I_{xx}$, $I_{yy}$, $I_{zz}$, $z_{CoG}$ | Lab bench | Bar, thread, onboard gyro, reference rod | 2.5 h | High |
| E4 | Thrust and motor speed map | $k_F$, $c_0$, $c_1$, $f_{max}$ | Lab bench | Scale (500 g), post, onboard RPM log | 2 h | High |
| E5 | Motor time constant | $\tau_m$ | Lab bench | Same rig as E4 | 1 h | High |
| E6 | Yaw torque and rotor inertia | $k_M$, $J_m$ | Short hover flights (or bench option) | Flow deck, 2 × 2 m free area | 1 h | Medium |
| E7 | Aerodynamic drag | $K_{D_\perp}$, $K_{D_\parallel}$ | Arena (or bench with wind) | Mocap, or fan and load cell | flight day | Medium |
| E8 | Validation flights | none new: checks the full model | Arena (flight day) | Mocap | flight day | High |
| E9 | Sensor noise (for the estimation team) | IMU noise, bias and bias drift | Lab bench | The drone itself | 40 min (30 min recording) | Medium (needed by estimation) |
| E10 | Flow deck sensors (for the estimation team) | Flow and height sensor noise, bias, rate, dropouts, scale; deck position | A: lab bench. B: arena | Ruler, tape measure, boxes or a stand. B: mocap | A: 20 min. B: 10 min | Medium (needed by estimation) |
| E11 | Mocap noise and latency (for the estimation team) | Mocap noise, rate, dropouts, latency | Arena | Mocap, a table | 10 min | Medium (needed by estimation) |

About 1.5 h of preparation (section 3) should be added. In total about 9 hours of lab time are needed for E1 to E6, plus time to print the rigs. Plan two to three lab days.

**Bench vs. arena.** The flight arena is borrowed for one or two days only and cannot be repeated (project spec). So everything that can be done on a bench (E1 to E5, E9) is done there, early and repeatably. E6 needs only a short hover in a free 2 × 2 m area, not the arena. Arena time is kept for what really needs it: E8, and E7 if we choose the flight-based method.

**No load cell.** The lab has no load cell (22.12.2026). All the motor experiments below need only a precision scale and the motor speed that the drone logs itself (section 3.3).

---

## 2. System definition

> [!NOTE]
> **Change from the first draft (22.12.2026), following Lior's suggestion.** The first draft had one system with 17 states, where the rotor speeds Ω₁..Ω₄ were part of the state. We now split it into two connected subsystems, where the rotor speeds are the **output of the motors** and the **input of the rigid body**.
>
> **Why:**
> - **Cleaner identification.** Each subsystem is identified on its own, with its own experiments: the motors on the bench (E4, E5), the rigid body with E1, E2, E3, E6 and E7. Errors in the motor model cannot leak into the body parameters, and the other way around.
> - **Smaller rigid-body model.** 13 states instead of 17, pure Newton-Euler physics.
> - **Easier to solve.** The motor time constant (about 50 ms) is much faster than the body dynamics, which makes the full 17-state ODE stiff.
>
> **What we keep:** for simulation and controller design the two subsystems are connected again, so the motor lag stays in the loop. This matters: in our ODE simulation, raising $\tau_m$ from 50 ms to 80 ms made the attitude controller unstable. A model that treats the rotor speeds as given inputs would never show this.
>
> **What it requires:** the rotor speeds must be **measured** in every experiment and flight where the rigid body is identified or validated (E6, E7 option B, E8). The firmware can log them (section 3.3).

```mermaid
flowchart LR
    in([ ]) -->|"PWM and V_bat"| motor["Motor subsystem<br/><small>identified by E4, E5</small>"]
    motor -->|"Ω (rotor speeds)"| rb["Rigid-body subsystem<br/><small>identified by E1, E2, E3, E6, E7, validated by E8</small>"]
    rb -->|"p, v, q, ω"| out([ ])

    style in width:0px,height:0px,stroke:none,fill:none
    style out width:0px,height:0px,stroke:none,fill:none
```

### 2.1 Conventions

![Top view: body axes, motor numbering and spin directions](images/fig01_top_view_conventions.png)

**Figure 1.** Top view: body axes, motor numbering and spin directions. M1 front right, M2 rear right, M3 rear left, M4 front left. M1 and M3 spin in one direction and M2 and M4 in the other. The $z_B$ axis points up. $L_a$ is the distance from the center of the drone to the motor shaft, and $\ell$ is the shorter lever arm used for roll and pitch, $\ell = L_a/\sqrt{2}$.

Frames: world z up, body x forward, y left, z up. SI units, radians, quaternions (team norms). A single value of $g$ = 9.81 m/s² is used. The motor speed $n$ is logged in RPM and must be converted before any fit:

$$\Omega = \frac{2\pi}{60}\,n$$

### 2.2 Inputs, states, outputs

**Motor subsystem** (one per motor, the four are identical)

| | What | Size | Units |
| --- | --- | --- | --- |
| **Input** | Motor command PWM (0 to 65535) and battery voltage $V_{bat}$ | 4 + 1 | -, V |
| **State** | Rotor speeds Ω₁..Ω₄ | 4 | rad/s |
| **Output** | Rotor speeds Ω₁..Ω₄, and from them each rotor's thrust and yaw torque | 4 | rad/s, N, N·m |
| **Measured on bench** | Scale reading, rotor speed (onboard log), battery voltage | - | g, RPM, mV |

**Rigid-body subsystem**

| | What | Size | Units |
| --- | --- | --- | --- |
| **Input** | Rotor speeds Ω₁..Ω₄ (output of the motor subsystem) | 4 | rad/s |
| **State** | Position p (world), velocity v (world), attitude q (quaternion, body → world), angular velocity ω (body) | 3 + 3 + 4 + 3 = 13 | m, m/s, -, rad/s |
| **Measured outputs** | Mocap: position and attitude. IMU: specific force and angular velocity. | - | m, -, m/s², rad/s |

### 2.3 Model

**Motor subsystem.** The ESC passes part of the battery voltage to the motor, so the motor speed depends on the effective voltage $V_m$ and not on PWM alone. The motor and propeller behave as a first-order system:

$$V_m = \frac{\text{PWM}}{65535}\,V_{bat}, \qquad \Omega_{cmd} = c_0 + c_1 V_m, \qquad \dot\Omega_i = \frac{\Omega_{cmd,i} - \Omega_i}{\tau_m}$$

Thrust and yaw (reaction) torque of each rotor, standard quadratic model:

$$f_i = k_F\,\Omega_i^2, \qquad \tau_{f,i} = k_M\,\Omega_i^2$$

If the residuals of the fits in E4 curve, a higher-order polynomial in $\Omega$ is used instead (Gräfe et al.[^2] use a cubic).

**Rigid-body subsystem** (Newton-Euler), with Ω₁..Ω₄ as inputs:

$$\dot{\mathbf p} = \mathbf v, \qquad m\dot{\mathbf v} = R\,\mathbf e_3 \sum_i f_i - m g\,\mathbf e_3 + \mathbf f_a$$

$$\dot{\mathbf q} = \tfrac12\,\mathbf q \otimes [0,\ \boldsymbol\omega], \qquad J\dot{\boldsymbol\omega} = \boldsymbol\tau - \boldsymbol\omega \times J\boldsymbol\omega$$

Torques from the four rotors (X configuration, lever arm $\ell$ along x and y). The yaw torque also has a part from accelerating the rotors themselves:

$$\tau_x = \ell(-f_1 - f_2 + f_3 + f_4), \quad \tau_y = \ell(-f_1 + f_2 + f_3 - f_4), \quad \tau_z = \sum_i s_i\left(\tau_{f,i} + J_m\dot\Omega_i\right), \quad s = (-1, +1, -1, +1)$$

Aerodynamic drag (simple model from Förster[^1], eq. 4.2):

$$\mathbf f_a = R\,K_{D}\,\Omega_\Sigma\,R^{T}\dot{\mathbf p}, \qquad K_{D} = \mathrm{diag}(K_{D_{\perp}}, K_{D_{\perp}}, K_{D_{\parallel}}), \qquad \Omega_\Sigma = \textstyle\sum_i |\Omega_i|$$

**Connected model (for simulation and control):** feed the output Ω of the motor subsystem into the rigid body. Together they give the full 17-state model of the first draft.

### 2.4 Parameters and literature values

Motor subsystem: $c_0$, $c_1$, $k_F$, $k_M$, $f_{max}$, $\tau_m$, $J_m$. Rigid-body subsystem: $m$, center of mass, $L_a$, $\ell$, $R_p$, inertia, drag.

| Parameter                   | Symbol                          | Units                                  | Brushed CF 2.0, Förster[^1]                   | CFB, Gräfe et al.[^2]                                                                                              | CFB, Crazyflow[^3]                   | CFB, Busetto et al.[^4]                              | Our ODE sim now                   | Experiment    |
| --------------------------- | ------------------------------- | -------------------------------------- | --------------------------------------------- | ------------------------------------------------------------------------------------------------------------------ | ------------------------------------ | ---------------------------------------------------- | --------------------------------- | ------------- |
| Mass                        | $m$                             | $\mathrm{kg}$                          | $0.028$                                       | $0.040$ (no guards), $0.044$ (with guards)                                                                         | $0.0434$                             | $0.045$                                              | $0.039$                           | E1            |
| Center of mass offset       | $x_{CoG}, y_{CoG}, z_{CoG}$     | $\mathrm{m}$                           | -                                             | not identified                                                                                                     | -                                    | -                                                    | $0$                               | E1, E3        |
| Arm length, center to motor | $L_a$                           | $\mathrm{m}$                           | -                                             | -                                                                                                                  | -                                    | -                                                    | $0.050$                           | E2            |
| Lever arm (roll, pitch)     | $\ell$                          | $\mathrm{m}$                           | -                                             | $0.0707$ given as "width", probably the motor-to-motor side, so $\ell \approx 0.0354$                              | -                                    | -                                                    | $0.0354$ ($0.050/\sqrt2$)         | E2            |
| Propeller radius            | $R_p$                           | $\mathrm{m}$                           | -                                             | -                                                                                                                  | -                                    | -                                                    | -                                 | E2            |
| Inertia                     | $I_{xx},\ I_{yy},\ I_{zz}$      | $\mathrm{kg\,m^2}$                     | $(1.66,\ 1.67,\ 2.93)\times 10^{-5}$          | $(1.8,\ 2.4,\ 3.0)\times 10^{-5}$ (no guards), $(3.3,\ 3.6,\ 5.9)\times 10^{-5}$ (with guards), fitted from flight | $(2.5,\ 2.8,\ 4.9)\times 10^{-5}$    | $(2.4,\ 2.4,\ 3.2)\times 10^{-5}$ (from a simulator) | $(2.5,\ 2.5,\ 4.0)\times 10^{-5}$ | E3            |
| Products of inertia         | $I_{xy},\ I_{xz},\ I_{yz}$      | $\mathrm{kg\,m^2}$                     | $(0.83,\ 0.72,\ 1.80)\times 10^{-6}$          | not identified                                                                                                     | -                                    | -                                                    | $0$                               | E3 (optional) |
| Thrust coefficient          | $k_F$                           | $\mathrm{N\,s^2/rad^2}$                | quadratic in command                          | $4.2\times 10^{-8}$\* (cubic in $\Omega$)                                                                          | $3.8\times 10^{-8}$\*                | $3.7\times 10^{-8}$                                  | no curve, thrust lag only         | E4            |
| Motor speed map             | $c_0,\ c_1$                     | $\mathrm{rad/s},\ \mathrm{rad/(s\,V)}$ | linear in command                             | $K = 2.9\times 10^{3}$ (per unit command)                                                                          | $c_0 \approx 310$, $c_1 \approx 630$ | -                                                    | -                                 | E4            |
| Max thrust per motor        | $f_{max}$                       | $\mathrm{N}$                           | $\approx 0.15$                                | not given ($T/W \approx 3$)                                                                                        | -                                    | -                                                    | $0.25$                            | E4            |
| Motor time constant         | $\tau_m$                        | $\mathrm{s}$                           | first-order discrete transfer function $H(z)$ | $0.050$                                                                                                            | $0.065$\*                            | not reported                                         | $0.050$                           | E5            |
| Yaw torque coefficient      | $k_M$                           | $\mathrm{N\,m\,s^2/rad^2}$             | $k = 0.005965\ \mathrm{m}$ (torque/thrust)    | $1.4\times 10^{-10}$\* (cubic in $\Omega$)                                                                         | $2.4\times 10^{-10}$\*               | $0.77\times 10^{-10}$                                | $k = 0.006\ \mathrm{m}$           | E6            |
| Rotor inertia               | $J_m$                           | $\mathrm{kg\,m^2}$                     | -                                             | $0.5\times 10^{-7}$                                                                                                | -                                    | -                                                    | -                                 | E6            |
| Drag                        | $K_{D_\perp},\ K_{D_\parallel}$ | $\mathrm{kg/rad}$                      | $-9.18\times 10^{-7},\ -10.31\times 10^{-7}$  | not modeled                                                                                                        | -                                    | -                                                    | linear, $0.01\ \mathrm{N\,s/m}$   | E7            |

\* Calculated for the second protocol draft from the published fits, at a speed of 1600 rad/s, close to hover.

**What this tells us:** several groups give values for our drone, but we cannot use them as they are, for three reasons:
1. **Different configuration.** Their values are for their setup (guards or no guards, battery, decks, markers). Guards alone change Gräfe et al.'s[^2] inertia by almost 2×, and the three published sets disagree with each other by up to 60 % (for example $I_{zz}$ and $k_M$). Two units of the same model also differ a little.
2. **Some values were fitted, not measured.** Gräfe et al.[^2] tuned the inertia until their simulation matched their flights, and Busetto et al.[^4] took theirs from a simulator. A fitted value can absorb other model errors, so it is not necessarily the true value.
3. **Some values are missing:** center of mass, products of inertia, drag, and for most sets the rotor inertia.

So we measure everything directly on our drone and use the published values only to detect gross errors: close values give confidence in both our method and the result, and large differences tell us where to look for a mistake or a configuration difference. Förster[^1] measured a different drone (the older brushed one), so we do not compare values with him. From Förster[^1] we take the **methods**, and a sense of the expected order of magnitude.

---

## 3. Lab preparation

### 3.1 Safety checklist

- Everyone in the lab wears safety glasses whenever a propeller may spin. Hair and sleeves tied back.
- Do not stand in the plane of the propellers. Do not touch the drone while the battery is connected, except in E3 (no motors running there).
- Every rig is bolted, clamped or held down with a weight. Before the first run, pull it by hand with a force greater than the maximum total thrust (about 1.2 N).
- Before every series, check that the propellers are seated properly.
- LiPo batteries: charge under supervision inside a dedicated bag. Do not use a swollen or dented cell. Stop a run when the voltage under load falls below 3.3 V.
- Limit a high-thrust run to 10 s, followed by at least 20 s of rest for the motors.
- Two people in every run with spinning motors: one at the computer and one watching the drone.
- **Stopping the motors.** The bench experiments use the override parameter `motorPowerSet.enable`. According to the firmware source[^5], as long as it is not zero, neither disarming nor the normal emergency stop will stop the motors, and losing the radio link does not stop them either. To stop: set `motorPowerSet.enable` to 0. Backup: disconnect the battery with an insulated pull cord. Test both methods **without propellers** before the first run.

### 3.2 Fixing the configuration

All experiments are done on the drone in the configuration expected in flight: battery, decks (including the Flow deck needed in E6), reflective markers, guards if used. Before starting, photograph the drone and give the configuration a name (for example CFB-A). Use only this configuration. If it changes, E1 and E3 must be repeated. Gräfe et al.[^2] show why: guards alone change the mass by 4 g and the inertia by almost 2×.

### 3.3 Firmware and data logging

- Install firmware version 2026.08 or later. Earlier versions (2026.04 was checked) do not log the motor speed[^6].
- Keep the default setting that enables **bidirectional DShot**. With it, each ESC reports its motor speed back to the flight controller, so **the drone measures its own rotor speeds**. This answers the main open question of our first draft, and is what makes the two-subsystem model of section 2 practical.
- Write a short script with the cflib library that sets the motor commands and records the variables of Table 1 to a CSV file every 10 ms. The variables are recorded in two groups: the motor group (PWM, motor speeds, battery voltage) and the motion group (gyroscope).
- In E5 it is preferable to log to a microSD card at 500 Hz, if available. Otherwise the radio link is enough. **We have no microSD deck (28.12.2026), so all logging below is over the radio.**
- All timestamps come from **the drone's clock**, not the computer's. This avoids the radio-delay problem that Förster[^1] could not remove (about 57 ms round trip, the same order as the motor time constant).
- **Additions for the estimation team (proposed):**
  1. **Flow group** (`motion.deltaX`, `motion.deltaY`, `motion.squal`, `motion.outlierCount`, `range.zrange`) in every run with the Flow deck fitted: E6, E7, E8, E10. `motion.squal` is the sensor's surface quality, which the flow noise depends on. In the arena it is logged together with mocap, which is the only way to get the flow noise and scale against a true velocity.
  2. **Received pose group** (`locSrv.x`, `y`, `z` and `locSrv.qx`, `qy`, `qz`, `qw`, two topics because of the 26-byte limit) in E11 only, where the motors are off and the link is quiet. Comparing it with the gyro on the drone's clock gives the mocap latency. In flights it is left out to save bandwidth: the PC's mocap recording shows what was sent.
  3. **Mocap recording** on the PC, separate from the drone, in every run with mocap: in a third terminal, `ros2 bag record /poses` (or the mocap system's own recording). This is the ground truth. The onboard estimate cannot be its own truth.
  4. **PC receive time** next to the drone's timestamp, for every packet. The filter will later run on a PC, so we need the delay and loss of the radio link as the PC sees it.
  5. **Onboard estimate as the benchmark** in every flight. The drone's own EKF output is the benchmark for our filter, so it is logged at the full 100 Hz in the same flight as the IMU, flow and mocap it was computed from. The flight scripts already log it: `att` (`stateEstimate.qx` … `qw`) and `posvel` (`stateEstimate.x` … `vz`), which they also need for their safety checks (box, tilt). Nothing new is added for it. Two extras are left for later, only if the radio has room: the compressed group `stateEstimateZ` (one topic instead of two, not yet tried through Crazyswarm2) and the filter's own variances (`kalman.varX`, `varY`, `varZ`, `varD0` … `varD2`).
- **Radio budget and how many flights.** Every log topic at 100 Hz is 100 packets per second from the drone, and in the arena the mocap poses go up the same link. Plan per run: bench runs 2 topics (motors, IMU); flights 5 topics (motors, IMU, `att`, `posvel`, flow), in the arena plus mocap going up; E10 3 topics (motors, IMU, flow); E11 4 topics (motors, IMU and the two received pose topics, motors off). Five topics is the most of any run, so **one flight per run should carry everything**, including the benchmark. No published packet-rate limit was found, so this is confirmed on the first lab day: run `s0_check.py --flight` with the full arena yaml file, then one short hover, and read the lost-sample percentage the scripts print for each topic.
  - **The rule for any split.** The IMU, flow, mocap recording and onboard estimate must come from the **same flight**, because the benchmark compares our filter with the drone's filter on the same data. These four are never split across flights.
  - **If more than about 2 % is lost**, in this order: (1) slow `motors` to 50 Hz (in flight it is needed for the battery check and the model-based predict, which does not need 100 Hz); (2) slow `att` and `posvel` to 50 Hz, which keeps the benchmark but coarser. Keep `imu` and `flow` at 100 Hz, because the estimation replay needs them. Note every change in the run's `.json` file.
  - **When a second flight is needed.** Only for the later extras (the variances), as a repeat of the same manoeuvre with one more battery. They show the filter's confidence and are not compared sample by sample, so a repeat flight is acceptable for them, not for the four signals above.

**Table 1.** Firmware parameters and log variables.

| Name | Meaning | Experiment |
| --- | --- | --- |
| `motorPowerSet.enable` | 0 = normal flight. 1 = direct PWM command to each motor, without battery voltage compensation. 2 = as 1, with the m1 command sent to all four motors | E4, E5 |
| `motorPowerSet.m1` … `m4` | Direct command, 0 to 65535 | E4, E5 |
| `motor.m1` … `m4` | PWM value actually sent to the motor, 0 to 65535 | E4, E5 |
| `motor.m1_rpm` … `m4_rpm` | Motor speed in RPM. The value 65535 marks an invalid sample | E4, E5, E6 |
| `pm.vbatMV` | Battery voltage in mV | E4, E5, E6 |
| `gyro.x`, `gyro.y`, `gyro.z` | Angular rate about the three axes in deg/s | E3, E6, E9 |
| `acc.x`, `acc.y`, `acc.z` | Accelerometer in units of g | E4, E5, E9 (and every flight) |
| `motion.deltaX`, `motion.deltaY` | Flow deck: optical flow, pixels counted since the last reading | E6, E7, E8, E10 |
| `motion.squal`, `motion.outlierCount` | Flow deck: surface quality (how much texture the sensor sees), and the count of rejected flow readings | E6, E7, E8, E10 |
| `range.zrange` | Flow deck: height from the laser sensor, mm | E6, E7, E8, E10 |
| `locSrv.x`, `y`, `z`, `qx`, `qy`, `qz`, `qw` | Mocap pose as received by the drone | E11 |

### 3.4 Calibration before the first run

- **Scale:** on a stable surface, zeroed.
- **Motor speed:** put reflective tape on one propeller and compare `motor.m1_rpm` with an optical tachometer at about 8000, 15000 and 20000 RPM. If they agree within 1 %, the drone's readings can be trusted. A constant ratio between them usually means the tachometer counts each blade, so divide its reading by the number of blades. *If no tachometer is available:* a phone recording of the motor sound gives the blade-pass frequency (number of blades × revolutions per second) as a rough cross-check.
- **Battery voltage:** compare `pm.vbatMV` with a multimeter and record the offset, if any.
- **Air:** on every lab day, record the room temperature and air pressure, because thrust is proportional to air density.

### 3.5 Repeats and uncertainty

Every result is reported as a mean with a 95 % confidence interval:

$$\overline{x} \pm t_{95}\,\frac{s}{\sqrt{N}}$$

$s$ is the standard deviation of the $N$ repeats. $t_{95}$ is 4.30 for three repeats and 2.78 for five. A measurement point is rejected only for a documented physical reason, for example a knock on the table.

---

## 4. Protocol template

Every experiment below has the same sections: **Goal, Background, Equipment, Setup and procedure, Raw data to record, Data processing, Checks, Risks.** Sections that do not apply are left out.

---

## E1. Mass and center of mass

**Goal.** Mass $m$ to ±0.1 g, and the horizontal offset of the center of mass, $x_{CoG}$ and $y_{CoG}$, relative to the geometric center, in the flight configuration. The height $z_{CoG}$ comes from E3.

**Background.** Every other experiment depends on these values. An offset center of mass means the four motors do not share the weight equally in hover, and the real lever arms are not all equal to $\ell$.

**Equipment.** Digital scale with 0.01 g resolution. Calipers. A rigid block at the height of the scale (adjusted with sheets of paper). Spirit level.

**Setup and procedure.**
1. Zero the scale and weigh the complete drone, including the battery. Lift, zero and repeat **5 times**.
2. Weigh separately, once each, the battery, every deck and the set of guards. Their sum with the bare drone should match the total mass.
3. Place the two front feet on the scale and the two rear feet on the block (Figure 2a). Check with the spirit level that the drone is horizontal and record the reading $R_f$. Repeat **3 times**, placing the drone anew each time.
4. Turn the drone so that the two left feet are on the scale (Figure 2b). Record $R_l$, **3 times**.
5. Measure the distance between the front and rear contact points, $a_x$, and between the left and right contact points, $a_y$.

![Placing the drone on the scale and on the block|878](images/fig02_cog_on_scale.png)

**Figure 2.** Placing the drone on the scale. (a) Front feet (M1, M4) on the scale. (b) Left feet (M3, M4) on the scale. Top row: top view. Bottom row: side view. A: scale. B: block. C: spirit level. The crossed circle is the center of mass (offset exaggerated). The red arrows are all the forces on the drone: its weight $mg$, the reaction of the scale ($R_f\,g$ or $R_l\,g$) and the reaction of the block ($R_b\,g$ or $R_r\,g$).

**Raw data to record.** Five total masses, the component masses, three $R_f$ and three $R_l$ (all in g), and $a_x$, $a_y$ (in mm).

**Data processing.** The mass is the mean of the five readings. The offsets come from a moment balance about the feet resting on the block. The scale readings $R$ are in grams, so the forces are $R\,g$. For Figure 2a, the reaction of the block $R_b\,g$ acts at the balance point itself, so its lever arm is zero and it drops out:

$$R_b\,g\cdot 0 + R_f\,g\,a_x - m g\left(\frac{a_x}{2} + x_{CoG}\right) = 0$$

Here $\frac{a_x}{2} + x_{CoG}$ is the distance from the rear feet to the center of mass. $R_b$ does not need to be measured, because the force balance gives $R_b = m - R_f$. Figure 2b is the same with $R_l$, $R_r$ and $a_y$. Solving for the offsets:

$$x_{CoG} = a_x\left(\frac{R_f}{m} - \frac{1}{2}\right), \qquad y_{CoG} = a_y\left(\frac{R_l}{m} - \frac{1}{2}\right)$$

A positive $x_{CoG}$ means the nose is heavier, a positive $y_{CoG}$ means the left side is heavier.

**Checks.**
- Air currents affect a reading at 0.01 g resolution. Switch off the air conditioner or use a draught shield.
- Expected mass: 34 g with legs or 37 g with guards according to the manufacturer[^7] (without decks). Compare also with Gräfe et al.[^2] (40 to 44 g).
- The offsets should be smaller than 2 mm.
- *Alternative check:* hang the drone by a string from two different points and photograph it with a plumb line (a string with a weight). Each vertical line drawn **on the drone** passes through the center of mass, so the two lines cross at it.

**Risks.** Changing the configuration later invalidates the results. Write the configuration name in the data file name.

---

## E2. Geometry

**Goal.** Arm length $L_a$, lever arm $\ell$ and propeller radius $R_p$.

**Background.** $\ell$ turns the thrust differences into roll and pitch torques (section 2.3), so an error in $\ell$ goes directly into the attitude dynamics.

**Equipment.** Calipers with 0.02 mm resolution and at least 150 mm length. Optional cross-check: a flatbed scanner, or a phone camera 1 m above the drone with a ruler in the picture.

**Setup and procedure.**
1. Remove the propellers and disconnect the battery.
2. Measure the two diagonals between the motor shafts: $d_{13}$ from M1 to M3, and $d_{24}$ from M2 to M4 (Figure 3a). Measure between the outer edges of the two shafts and subtract one shaft diameter (Figure 4).
3. Measure the sides the same way: front-to-rear $s_x$ (two pairs) and right-to-left $s_y$ (two pairs).
4. Measure the tip-to-tip diameter of the four propellers. $R_p$ is half the diameter.
5. Repeat each measurement 3 times, preferably by two different people.
6. *Added for estimation:* with the Flow deck fitted, measure where the flow sensor's lens sits relative to the geometric centre: $x_{flow}$ forward, $y_{flow}$ left, $z_{flow}$ up (negative, below the centre). 3 repeats. Later corrected for the CoG offset from E1 and E3.

![Measured and calculated distances in the top view|877](images/fig03_geometry_distances.png)

**Figure 3.** (a) Measured distances: the diagonals $d_{13}$ and $d_{24}$, and the sides $s_x$ and $s_y$. (b) Calculated distances: the arm length $L_a$ and the lever arm $\ell$. $R_p$ is the propeller radius.

![Measuring the distance between two shafts](images/fig04_caliper_shafts.png)

**Figure 4.** The calipers measure $W$ between the outer edges. Subtracting one shaft diameter $D_s$ gives the distance between the centers.

**Raw data to record.** Two diagonals, four sides and four propeller diameters, and the Flow deck position $x_{flow}$, $y_{flow}$, $z_{flow}$, three repeats each (in mm).

**Data processing.**

$$L_a = \frac{d_{13} + d_{24}}{4}, \qquad \ell = \frac{\overline{s}_x + \overline{s}_y}{4}$$

**Checks.**
- The nominal diagonal is 100 mm[^7], so $L_a \approx 50$ mm and $\ell \approx 35.4$ mm.
- Geometric check, within 1 %: $\ell = L_a/\sqrt{2}$.
- This also resolves the "width" of 70.7 mm in Gräfe et al.[^2]: it matches the side $s_x = 2\ell$.

---

## E3. Moments of inertia (bifilar pendulum)

**Goal.** $I_{xx}$, $I_{yy}$, $I_{zz}$ to about ±3 %, and the height of the center of mass $z_{CoG}$.

**Background.** The drone hangs on two equal vertical threads and twists back and forth about the vertical axis. The larger the inertia, the slower the oscillation. Förster[^1] (chapter 2) compared several methods and chose a pendulum, with an encoder on a bearing. The bifilar pendulum is simpler and well established for small UAVs (Jardin and Mueller[^9]). Gräfe et al.[^2] instead fitted the inertia from flight trajectories, which makes our direct measurement a useful cross-check. Here the **onboard gyroscope** measures the oscillation, so no camera or encoder is needed.

Where the formula comes from: twisting by a small angle $\theta$ tilts each thread by $\frac{d\theta}{2L}$. Each thread carries $\frac{mg}{2}$, so its horizontal part pushes back with a torque, and together $\tau = \frac{mgd^2}{4L}\theta$. This is a spring, $I\ddot\theta = -\frac{mgd^2}{4L}\theta$, with period $T = 2\pi\sqrt{\frac{4IL}{mgd^2}}$. Solving for $I$ gives equation (E3.2).

**Equipment.**
- Rigid horizontal bar on a stand, with two notches 70.7 mm apart (or according to the measured $s_x$, $s_y$).
- Thin thread that does not stretch, for example 0.1 mm braided fishing line.
- Calipers, ruler or tape measure (1 mm), spirit level, phone camera.
- Reference body: steel rod, 6 mm diameter, 120 mm long (about 27 g). Can be changed according to the parts we have.

![The three hanging positions|854](images/fig05_bifilar_positions.png)

**Figure 5.** The three hanging positions. A: nose up, for $I_{xx}$. B: left side up, for $I_{yy}$. C: upside down, on two Y-shaped threads, for $I_{zz}$. The threads are vertical and parallel, a distance $d$ apart, with free length $L$.

**Setup and procedure.**
1. The battery is connected so the gyroscope can record, and the propellers are fitted because they are part of the inertia. Do not run a motor script, do not arm the drone, and verify that `motorPowerSet.enable` is 0.
2. First check the method with the steel rod (see Checks). The result should match the calculated inertia within 3 %.
3. Switch on the drone while it lies still on the table, and wait for the gyroscope calibration to finish.
4. Hang the drone in position A with loops around the mounts of M1 and M4. Set $L$ to about 500 mm. The two thread lengths must be equal within 1 mm.
5. Measure $d$ at the top and at the bottom (difference at most 0.5 mm). Measure $L$ on both threads.
6. Take one photograph from the side, at the drone's eye level, for $z_{CoG}$.
7. Twist the drone by 5° to 10° about the vertical axis and release it without pushing. The maximum angular rate should stay below 45 deg/s.
8. Wait for any sideways swinging to die out, then record the gyroscope for 30 s.
9. Repeat for **5 releases**. After the third, take the drone down and hang it again.
10. Repeat steps 4 to 9 in position B (loops on M3 and M4). Then position C: one split thread connects the two front mounts and the other the two rear mounts, with the knots exactly above the midpoints of the sides.

**Raw data to record.**

| Quantity | Unit | When |
| --- | --- | --- |
| Hanging position and repeat number | - | every repeat |
| $d$ at top and bottom, $L$ left and right | mm | every hanging |
| Time and angular rate about the vertical axis: position A `gyro.x`, B `gyro.y`, C `gyro.z` | s, deg/s | 30 s every repeat, 100 Hz |
| Side photograph in position A | - | once |

**Data processing.**

*Step 1: period.* The angular rate is a decaying cosine:

$$\omega(t) = A\,e^{-\sigma t}\cos\left(\frac{2\pi}{T}\,t + \varphi\right) + b \tag{E3.1}$$

Run an FFT first. Its dominant peak gives the frequency as an initial guess. Then fit (E3.1) by nonlinear least squares and take the period $T$.

*Step 2: inertia.*

$$I = \frac{m\,g\,d^2\,T^2}{16\,\pi^2\,L} \tag{E3.2}$$

*Step 3: height of the center of mass.* In the side photograph of position A, measure the angle $\varphi_s$ between the plane of the motor mounts and the vertical (for example the thread). Then

$$\lvert z_{CoG}\rvert = \left(\frac{s_x}{2} - x_{CoG}\right)\tan\varphi_s$$

The center of mass lies on the side of the mount plane through which the vertical line from the threads passes.

*Step 4: uncertainty of a single value.*

$$\frac{\delta I}{I} = \sqrt{\left(\frac{\delta m}{m}\right)^2 + \left(\frac{2\,\delta d}{d}\right)^2 + \left(\frac{2\,\delta T}{T}\right)^2 + \left(\frac{\delta L}{L}\right)^2}$$

**Checks.**
- **Reference rod (verification of the method, as Förster[^1] did with a test body).** Hang the rod horizontally on the two threads, twist gently and release. Film at 60 fps for 30 full oscillations. Mark the start and end frames at the same peak, $T = \frac{f_{end} - f_{start}}{60 \times 30}$. Put $T$ and the rod mass $M$ into (E3.2) and compare with $I_{rod} = M\left(\frac{l_{rod}^2}{12} + \frac{r_0^2}{4}\right)$. Agreement within 3 % is required.
- Expected periods with $L$ = 500 mm: about 1.0 s in positions A and B, about 1.3 s in C.
- If a second frequency appears in the FFT, the drone is also swinging sideways. Reject the recording and release more gently.
- In positions A and B the drone should hang within about 10° of vertical. A larger tilt mixes the axes. Correct it by moving the loops.
- Physical check: each moment of inertia is smaller than the sum of the other two, and $I_{zz}$ is the largest.
- Compare with the published values in section 2.4 for gross errors only.

**Risks.** The dominant error is the thread distance $d$: 0.5 mm changes the result by 1.4 %. Large angles break the small-angle formula (keep below 10°). Threads that stretch.

**Optional: products of inertia.** Measuring about three more, diagonal axes gives the full inertia matrix (Förster[^1], eq. 2.2). Förster found them about 10× smaller than the main moments, so they are done only if time allows.

---

## E4. Thrust coefficient and motor speed map

**Goal.** In one series of runs: the thrust coefficient $k_F$, the map from PWM and battery voltage to motor speed ($c_0$, $c_1$), and the maximum thrust $f_{max}$.

**Background.** The controller computes thrust in newtons, but the motors receive a PWM command. This experiment gives both halves of that link: PWM and voltage to rotor speed, and rotor speed to thrust. Förster[^1] (section 3.3) measured at steady state with a load cell, averaging over about 10 s because the signal is noisy. We have no load cell, so the drone is mounted **upside down on a tall post on a scale**: the thrust presses the drone down onto the scale, and the air is blown upwards, away from the scale and the table, so there is no ground effect (which Förster found in his verification). Because the drone logs its own rotor speeds, the thrust can be fitted against $\Omega$ directly.

Only thrust is needed here. Roll and pitch torques are not a separate motor property: they come from thrust times the lever arm $\ell$ (section 2.3). The yaw torque is measured in E6.

**Equipment.**
- Digital scale, 0.01 g resolution, capacity at least 500 g.
- 3D-printed post, 250 mm high, on a heavy base (150 to 250 g).
- Four charged batteries.
- Computer with Crazyradio and the logging script.

![The thrust rig](images/fig06_thrust_rig.png)

**Figure 6.** The thrust rig. A: scale. B: heavy base. C: thin post. D: the drone, mounted upside down. The thrust $F$ presses on the scale and the air is blown upwards. The distance $h$ is at least 250 mm.

**Setup and procedure.**
1. Mount the drone upside down on the post. Place the rig on the scale and make sure no wires touch anything. Connect a full battery and record the rest reading $R_0$.
2. Set the four motor commands to 15000, then set `motorPowerSet.enable` to 1. In this mode the drone does not need to be armed.
3. Wait 2 s, then record the mean reading $R$ over 5 s while the script logs the other variables.
4. Go through nine levels: PWM from 15000 to 55000 in steps of 5000. Rest the motors 20 s after every three levels.
5. Stop the motors and record the rest reading again. If it changed by more than 0.05 g, repeat the series.
6. Do 3 series: rising, falling, rising (the falling series checks for hysteresis). Use a charged battery for each series.
7. **Maximum thrust:** with a full battery, command 65535 for 2 s, 3 times, with 60 s rest between.

**Raw data to record.**

| CSV column | Unit | Source |
| --- | --- | --- |
| sweep, level | - | script |
| R0, R | g | scale |
| pwm1 … pwm4 | 0 to 65535 | `motor.m1` … `m4` |
| n1 … n4 | RPM | `motor.m1_rpm` … `m4_rpm` |
| vbat | mV | `pm.vbatMV` |
| gyro_x … gyro_z, acc_x … acc_z | deg/s, g | `gyro.*`, `acc.*` (added for estimation: vibration noise with the motors spinning) |
| temp, pressure | °C, hPa | once a day |

**Data processing.**

*Step 1: thrust.* With the scale readings in kg: $F_{tot} = g\,(R - R_0)$.

*Step 2: thrust coefficient.* For each point $j$, sum the squared speeds of the four motors and fit a line through the origin:

$$S_j = \sum_{i=1}^{4}\Omega_{i,j}^2, \qquad k_F = \frac{\sum_j S_j\,F_{tot,j}}{\sum_j S_j^2}$$

*Step 3: motor speed map.* $V_m = \frac{\text{PWM}}{65535}V_{bat}$ and $\Omega = c_0 + c_1 V_m$. Fit $c_0$, $c_1$ by linear regression over all motors and series. The line is valid only in the measured range. This is also our **battery voltage effect**: the same PWM gives less speed, and so less thrust, on a weaker battery.

*Step 4: air density.* To use $k_F$ on another day or in the arena: $k_F^{new} = k_F\,\frac{\rho_{new}}{\rho_{lab}}$, with $\rho = \frac{p}{287.05\,T_K}$.

**Checks.**
- Plot the residuals. If they curve, also fit a second-order polynomial in $\Omega$ (or the cubic of Gräfe et al.[^2]). If the fits differ by more than 3 % around hover, report the polynomial too.
- Expected at PWM 35000 and 3.9 V: total thrust about 40 g, speed about 15000 to 16000 RPM.
- Expected map from published data[^3]: $c_0 \approx 310$ rad/s and $c_1 \approx 630$ rad/(s·V).
- $R^2$ of both fits should exceed 0.99.
- A motor whose speed deviates by more than 3 % from the other three at the same command has a damaged propeller or bearing.
- Maximum thrust at most about 0.3 N per motor (30 g, datasheet[^7]).
- In flight (E8): the hover thrust $4k_F\Omega^2$ must equal $mg$.

**Risks.** Propeller hitting the post. Motor heating at high command (keep the rest times). Loose mount (vibration). Rig lifting off: the base must be heavy enough.

---

## E5. Motor time constant

**Goal.** The time constant $\tau_m$: how fast the motor speed follows a change in the command.

**Background.** How fast a motor reaches a new speed directly limits the attitude controller. In our ODE simulation, changing $\tau_m$ from 50 ms to 80 ms made the attitude loop unstable with the current gains. Gräfe et al.[^2] found $\tau_m$ = 50 ms for the CFB, with an infrared sensor under the propeller. Förster[^1] (section 3.4) used sinusoidal inputs and could not fully remove the radio delay (about 57 ms round trip). Here the drone logs both the command and the speed on its own clock, which removes that problem. A kitchen scale is far too slow for a 50 ms time constant, so only the logged rotor speed is used.

**Equipment.** The rig from E4 (Figure 6) with all propellers (the propeller is part of the motor's load, so without it $\tau_m$ would come out too short). Two charged batteries. Computer with Crazyradio and a script that switches the commands and logs the data.

**Setup and procedure.**
1. Mount the drone upside down on the post, as in E4.
2. Connect a full battery and start logging the motor group at 100 Hz (or 500 Hz to microSD, if available).
3. Set `motorPowerSet.m1` to 30000, then set `motorPowerSet.enable` to 2. In this mode all four motors get the m1 command, and the drone does not need to be armed. Wait 2 s until the speed settles.
4. **Steps around hover:** the script switches the command to 42000 for 0.6 s and back to 30000 for 0.6 s, for 20 cycles. The hover command (about 35000) is between the two values. Each wait is about ten time constants, so the speed settles before the next step.
5. Stop the motors by setting `motorPowerSet.enable` to 0, and stop the logging.
6. Rest 60 s, change the battery and repeat. The 2 series give 80 steps per motor, half rising and half falling.
7. *Optional, as in Förster[^1]:* sinusoidal commands around hover at 10 or more frequencies from about 0.5 Hz to 20 Hz. The gain and phase lag at each frequency (a Bode plot) check that the motor really is first order, and separate a pure delay from the motor lag.

**Raw data to record.**

| CSV column | Unit | Source |
| --- | --- | --- |
| series | - | script |
| t | ms | timestamp, the drone's clock |
| pwm1 … pwm4 | 0 to 65535 | `motor.m1` … `m4` |
| n1 … n4 | RPM | `motor.m1_rpm` … `m4_rpm` |
| vbat | mV | `pm.vbatMV` |
| gyro_x … gyro_z, acc_x … acc_z | deg/s, g | `gyro.*`, `acc.*` (added for estimation: vibration noise with the motors spinning) |

**Data processing.**

*Step 1: splitting into steps.* Reject samples with the value 65535 and convert the speeds to rad/s. Find every change in the logged PWM, and cut a window from 0.1 s before it to 0.5 s after it. Each window is one step.

*Step 2: fitting.* After a step at time $t_0$ the speed moves from $\Omega_0$ to the final value $\Omega_{ss}$:

$$\Omega(t) = \Omega_{ss} + (\Omega_0 - \Omega_{ss})\,e^{-(t - t_0)/\tau_m}$$

Fit $\Omega_0$, $\Omega_{ss}$, $t_0$ and $\tau_m$ to each step of each motor by nonlinear least squares. Fitting $t_0$ too absorbs the sampling delay.

![Response to a rising step|815](images/fig07_motor_step.png)

**Figure 7.** Response to a rising step (illustration). Dots: samples at 100 Hz. Line: the fit. After one time constant, 63 % of the change is complete.

*Step 3: averaging.* Report the mean and standard deviation of $\tau_m$ over all steps, and separately for rising ($\tau_{m,up}$) and falling ($\tau_{m,down}$) steps.

**Checks.**
- A difference of about 10 % between $\tau_{m,up}$ and $\tau_{m,down}$ is normal, and a single value is enough. If it is much larger, check the battery and the fit, and keep both values in the model.
- Determine the moment of the step from the **logged** PWM, never from when the computer sent the command (the radio delay varies).
- Compare with Gräfe et al.[^2] (50 ms) and Crazyflow[^3] (65 ms).

**Risks.** At 100 Hz there are only about 5 samples per $\tau_m$. This is why the microSD at 500 Hz is preferred. Without it, the many repeated steps (80 per motor) make up for the low rate.

---

## E6. Yaw torque coefficient and rotor inertia

**Goal.** The yaw torque coefficient $k_M$ and the rotor inertia $J_m$.

**Background.** M1 and M3 spin one way, M2 and M4 the other, so in hover their reaction torques cancel. To yaw, the controller speeds up one pair and slows down the other. The resulting torque is only about 1 mN·m, too small for our scale on the bench, but it can be calculated from the angular acceleration in a short hover flight. The yaw torque has two sources: the air drag on the propellers ($k_M\Omega^2$) and the acceleration of the rotors themselves ($J_m\dot\Omega$).

![Motor spin directions at the start of a left turn](images/fig08_yaw_turn.png)

**Figure 8.** Top view at the start of a left turn (positive). Thick red arrows: the pair that speeds up (M2, M4). Thin blue arrows: the pair that slows down (M1, M3).

**Equipment.** Flow deck for holding position (fitted also in E1 and E3, because it changes the mass and inertia). Free area of about 2 × 2 m, three charged batteries. Computer with Crazyswarm2[^8], logging the motor group and the motion group. Optional: the tracking cameras, only if the Flow deck does not hold position well.

**Setup and procedure.**
1. Verify that `motorPowerSet.enable` is 0 (the flight controller controls the motors) and that `stabilizer.controller` is 1 (PID). Without cameras, run Crazyswarm2 with `mocap:=False`.
2. Start logging both groups at 100 Hz, arm, and take off to 1 m in 2 s.
3. Hover 3 s until the drone settles.
4. **Yaw turns:** turn 60° left in 1 s, wait 0.5 s, return in 1 s, wait 0.5 s, for **6 cycles**. Each turn is one `goTo` command with `relative=True`, no change of position, angle in radians (60° = 1.047).
5. Land, disarm and stop logging. Do **3 flights**, each with a charged battery, after one trial flight with 30° turns.
6. Land immediately if the drone drifts more than 30 cm or the battery falls below 3.5 V.

![Expected recording|892](images/fig09_yaw_expected.png)

**Figure 9.** Expected recording (simulation, two cycles). Top: yaw angle. Bottom: mean speed of each pair. In a left turn M2 and M4 speed up first, then M1 and M3 speed up to stop the turn.

**Raw data to record.**

| CSV column | Unit | Source |
| --- | --- | --- |
| flight | - | script |
| t | ms | timestamp, the drone's clock |
| n1 … n4 | RPM | `motor.m1_rpm` … `m4_rpm` |
| wz | deg/s | `gyro.z` |
| vbat | mV | `pm.vbatMV` |
| flow_x, flow_y, squal, outliers, zrange | pixels, -, -, mm | `motion.deltaX`, `motion.deltaY`, `motion.squal`, `motion.outlierCount`, `range.zrange` (added for estimation: Flow deck rate and dropouts in flight) |

**Data processing.**

*Step 1: signals.* Convert the motor speeds and `gyro.z` to rad/s. Interpolate both groups to a common 10 ms time base (they are not sampled at the same moments). Pass everything through the same 15 Hz low-pass filter without phase shift, then differentiate.

*Step 2: pair differences.* For each sample in the turning part:

$$S = -\Omega_1^2 + \Omega_2^2 - \Omega_3^2 + \Omega_4^2, \qquad D = -\dot\Omega_1 + \dot\Omega_2 - \dot\Omega_3 + \dot\Omega_4$$

*Step 3: regression.* With $I_{zz}$ from E3, a linear regression gives $k_M$, $J_m$ and a constant offset $b$:

$$I_{zz}\,\dot\omega_z = k_M\,S + J_m\,D + b$$

Fit each flight separately. Report the mean of the three flights and the spread.

**Checks.**
- Expected $k_M$ in the range $0.8$ to $2.4\times 10^{-10}$ N·m·s²/rad², and $J_m \approx 5\times 10^{-8}$ kg·m² (section 2.4).
- Plot both sides of the regression equation against time. A shift between the curves means the two log groups are not synchronised.
- A negative $k_M$ means a wrong motor order or a wrong sign in $S$.
- The three flights should agree within 10 %.
- Ratio check with E4: $k_M/k_F$ is the torque-to-thrust ratio, about 0.006 m for the brushed Crazyflie (Förster[^1]). The CFB value should be of the same order.

**Risks.** An error in $I_{zz}$ goes directly into $k_M$ (5 % in $I_{zz}$ gives 5 % in $k_M$). So E3 must be done first.

**Bench option (if flying is not possible).** Mount the drone on a low-friction vertical pivot (a small ball bearing or a lazy-Susan bearing). Either attach a rigid rod of known length $r$ whose end rests on the scale, so $\tau_z = F_{scale}\,r$ while one diagonal pair spins, or leave the rod off and use the onboard gyro: $\tau_z = (I_{zz} + I_{pivot})\,\dot\omega_z$. The torque is tiny, so use a long rod (about 20 cm) and expect a noisy result.

---

## E7. Aerodynamic drag

**Goal.** Drag coefficients $K_{D_\perp}$ (horizontal) and $K_{D_\parallel}$ (vertical) of the simple model in section 2.3.

**Background.** Förster[^1] (chapter 4) tried to fit drag from flight data with Vicon, but rejected it because the brushed Crazyflie was too small to carry enough markers. Instead it blew air on the drone mounted on the load cell, with a fan, a tube, a funnel and a honeycomb to make the flow even, at 3 angles and 5 wind speeds, for 7 motor commands (112 runs). None of the CFB parameter sets in section 2.4 model aerodynamic drag. At the low speeds we fly, drag is small, so until it is measured we can start from Förster's values and treat it as model uncertainty.

**Option A, bench, as in Förster[^1]:** wind generator + force sensor + anemometer. Needs a load cell, which we do not have.

**Option B, arena (proposed):** the CFB is heavier and can carry a marker deck, so the flight-based method that Förster[^1] could not use may work now. Fly straight passes at constant speeds (for example 0.5, 1.0, 1.5 m/s) in x, y and z. From mocap (position, attitude) and the onboard log (measured rotor speeds → thrust via $k_F$ from E4), compute $\mathbf f_a$ from section 2.3 and fit $K_{D_\perp}$ and $K_{D_\parallel}$ by least squares.

**Equipment.** A: fan, tube, honeycomb, anemometer, load cell. B: arena, mocap, marker deck, flight scripts.

**Setup and procedure (B).**
1. Rehearse the flight script in simulation first.
2. Fly each speed and direction 3 times. Log mocap and the onboard motor and motion groups. Also log the flow group, and record mocap on the PC (section 3.3).

**Data processing.** Numerically differentiate the mocap position (with filtering), use the E4 thrust coefficient, solve least squares for $K_{D_\perp}$ and $K_{D_\parallel}$.

**Checks.** Predict the tilt angle needed to hold a constant horizontal speed and compare with the measured tilt.

**Risks.** Option B uses arena time, which is limited. Noise from differentiating position. Option A needs a load cell and a wind generator.

---

## E8. Validation flights (flight day)

**Goal.** Check that the identified model predicts real flight. No new parameters.

**Setup and procedure.** In every flight, log the motor commands and the rotor speeds (needed as inputs to the rigid-body model, see section 2). Also log the IMU and the flow group, and record mocap on the PC (section 3.3): the estimation team replays these flights through its filter against the mocap truth to tune its process noise (Q). Fly at least two sets of these flights, one to tune and one to check. For the estimation team, add one more flight, `e8_validation.py --test estimation`, flown twice: hover 60 s at 1.0 m, smooth steps of 0.5 m in x, 0.3 m in y (the safety box is ±0.5 m in y) and 0.5 m in z, each out and back, a slow 90° yaw turn over 6 s and back, then slow straight passes of 0.6 m at about 0.2 m/s at 1.0 m and at 0.5 m height (about 2.5 min per flight). Fly with the Flow deck fitted, as in the rest of the configuration.
1. Hover 30 s: compare the hover rotor speed with E4 ($4k_F\Omega^2 = mg$) and the mass from E1.
2. Position steps of 0.5 m in x and z: compare with the simulation step response.
3. Yaw step: checks $I_{zz}$ and $k_M$ together (as in E6 and Gräfe et al.[^2]).
4. Optional, as in Gräfe et al.[^2]: short roll and pitch maneuvers to cross-check $I_{xx}$ and $I_{yy}$.

**Data processing.** Run the same commands in the simulation with the identified parameters. Report the error between simulated and measured trajectories. This is the "sim vs. reality" gap the project is about.

**Risks.** One-day arena. Plan the order, rehearse in simulation, prepare spare batteries and propellers.

---

## E9. Sensor noise (for the estimation team)

**Goal.** IMU noise and bias, to give the EKF realistic Q and R values.

**Setup and procedure.** Drone at rest on a table, motors off, in the flight configuration: log `gyro` and `acc` at the highest rate for **30 minutes** (proposed, was 10). The longer run shows how much the IMU bias drifts, which 10 minutes cannot. Use a fully charged battery and note the room temperature at the start and end. Keep the drone still for the first 2 s after power-up, for the firmware's gyro calibration. The noise with the motors spinning comes from the IMU logged in E4 and E5 (levels around hover, PWM 30000 to 40000), so no extra motor run is needed.

**Data processing.** Standard deviation, mean (bias), and if time allows an Allan variance plot.

---

## E10. Flow deck sensors (for the estimation team)

**Goal.** Everything the estimation filter assumes about the Flow deck: height sensor noise (as a function of height), bias and rate; optical flow noise, rate and dropouts; flow scale. The deck position comes from E2.

**Background.** The Flow deck has an optical flow camera that counts how many pixels the floor slides past, and a laser height sensor (ToF). The filter turns flow into velocity using the height, so errors in both matter. The firmware has a noise model for the height sensor and one fixed noise value for flow (`flowdeck.flowStdFixed`). This experiment checks them on our deck and floor.

**Equipment.** Flow deck fitted (flight configuration). Tape measure. Boxes or a stand to hold the drone still and level at known heights. A spirit level. The floor surface we will fly over, with a plain area for the dropout check. Part B: the mocap arena.

**Setup and procedure. Part A (bench, no mocap, about 20 min, motors off).**
Script: `e10_flow_deck.py --config CFB-A --part A` with `crazyflies_flow.yaml`. Each step starts when Enter is pressed and runs for a fixed time.
1. Start logging the flow group and the IMU group at 100 Hz.
2. **Known heights:** hold the drone level and still, sensor facing down over the textured floor, at 0.3, 0.6, 1.0, 1.5 and 2.0 m (measured to the sensor with the tape measure), 30 s each. The script asks for each height in turn.
3. **Plain floor:** at 0.5 m, slowly move the drone by hand from the textured floor onto the plainest floor area and back, 3 times. This shows when flow drops out.
4. **Too low:** lower the drone slowly from 0.3 m to the floor once.

**Setup and procedure. Part B (flight day, with mocap, about 10 min, motors off).**
Script: `e10_flow_deck.py --config CFB-A --part B` with `crazyflies_arena.yaml`.
1. Log the flow group (with `motion.squal`) and record mocap on the PC. The flow data from the E7 and E8 flights, logged the same way, adds the same comparison in real flight.
2. **Known heights again:** 30 s each at 0.5 and 1.0 m, now with mocap height as the reference.
3. **Steady moves:** at about 0.5 m and 1.0 m height, move the drone by hand along x, then along y, at a slow steady speed (about 0.3 to 0.5 m/s), 5 passes each, 8 s per pass. Keep it level.

**Raw data to record.**

| CSV column | Unit | Source |
| --- | --- | --- |
| t | ms | timestamp, the drone's clock |
| label | - | script (for example `h0.30`, `x0.50_1`, `plain2`); the heights are in the run's `.json` |
| flow_x, flow_y | pixels | `motion.deltaX`, `motion.deltaY` |
| squal, outliers | - | `motion.squal`, `motion.outlierCount` |
| zrange | mm | `range.zrange` |
| gyro_x … gyro_z | deg/s | `gyro.*` (to remove rotation from the flow) |
| x, y, z, qx … qw | m, - | mocap (part B) |

**Data processing.**
- Height sensor: at each known height, std of `zrange` (noise), mean minus true height (bias), readings per second (rate). Compare the std with the firmware's noise model to get a scale factor.
- Flow: std of the pixel counts while still (noise, x and y separately), readings per second, gaps longer than two normal periods (dropouts), and where they start in steps 3 and 4. Relate the noise and the dropouts to `motion.squal`.
- Flow scale (part B): predict the pixel counts from the mocap velocity and height with the firmware's camera model, and fit the slope of measured against predicted, x and y separately (1.0 = matches).

**Checks.** Expected rates about 100 Hz for flow and 40 Hz for height. Height noise should grow with height. Flow scale within about 10 % of 1.0.

**Risks.** A tilted drone changes both readings: keep it level. Hands or the stand in the sensor's view. Lighting changes over the plain floor.

---

## E11. Mocap noise and latency (for the estimation team, flight day)

**Goal.** Mocap position and attitude noise, rate and dropouts, and the delay from the cameras to the drone (latency).

**Background.** The filter needs to know how noisy and how late the mocap poses are. Noise is measured with the drone still. Latency is measured by comparing two views of the same sharp rotation on the drone's own clock: the gyro sees it at once, the received mocap pose sees it later.

**Equipment.** The mocap arena, the drone in the flight configuration, a table.

**Setup and procedure (about 10 min, motors off).** Use the server file `crazyflies_arena_still.yaml`, which logs the IMU and the received pose, and run `e9_imu_noise.py --config CFB-A --name E11 --minutes 6`, doing steps 1 and 2 during the 6 minutes. Record mocap on the PC (`ros2 bag record /poses`).
1. Drone still on the table in the middle of the volume, 2 min. Then 2 min near an edge.
2. Hold the drone by its frame (markers uncovered) and make 10 sharp yaw twists of about 45°, with a short pause after each. Then 10 sharp roll twists.

**Raw data to record.** IMU (`gyro.*`, `acc.*`), received pose (`locSrv.*`), all at 100 Hz with the drone's time and the PC receive time. The mocap recording.

**Data processing.**
- Noise: std of position and of attitude angles, per axis and per spot. Rate and dropouts from the mocap recording and the received pose.
- Latency: differentiate the received yaw to get a yaw rate. Find the time shift that best lines it up with `gyro.z` (cross-correlation, refined between samples with a parabola fit). Add the gyro filter's own delay (about 3 ms). Check with roll and `gyro.x`.

**Checks.** Without a microSD deck both signals come at 100 Hz, so one sample is 10 ms. The cross-correlation over 20 sharp moves still resolves a few ms. Expect a total of about 10 to 30 ms.

---

## 5. Equipment list

| Item | For | Do we have it? |
| --- | --- | --- |
| Precision scale (0.01 g resolution, at least 500 g capacity) | E1, E4, E5 | ? |
| Calipers (0.02 mm, at least 150 mm) | E1, E2, E3 | ? |
| Rigid block at scale height, spirit level | E1 | to prepare |
| Bar with two notches, stand, braided fishing line | E3 | to build |
| Steel reference rod (6 mm × 120 mm) | E3 | to find |
| 3D-printed 250 mm post on a heavy base | E4, E5 | to print |
| Four charged batteries, LiPo charging bag | E4, E5, E6 | ? |
| Crazyradio and laptop with cflib and Crazyswarm2 | E3 to E9 | ? |
| Firmware 2026.08 or later | E4, E5, E6 | to install |
| Flow deck | E6, E10, flights (and E1, E3 for the configuration) | ? |
| Optical tachometer and reflective tape | calibration (section 3.4) | ? (phone audio as fallback) |
| Multimeter | calibration | ? |
| microSD deck | E5 (500 Hz logging) | **no** (28.12.2026): all logging over the radio |
| Thermometer and barometer (or a phone) | E4 | yes |
| Safety glasses, pull cord for the battery | all motor runs | to prepare |
| Load cell | E7 option A | **no**, can we borrow one? |
| Tape measure, boxes or a stand for known heights | E10 | ? |
| Mocap arena and marker deck | E7 option B, E8, E10 B | flight day |

## 6. Open questions

1. Can we confirm on our drone that firmware 2026.08 logs `motor.m1_rpm` with bidirectional DShot, and that `motorPowerSet.enable` behaves as described (including how to stop it)? Test without propellers first.
2. Which equipment is available in the lab? We know there is no load cell. Is there a precision scale and a tachometer? (No microSD deck. We fly with the Flow deck.)
3. Can we reuse the published values and only verify them, or should we measure everything ourselves?
4. Which flight configuration (guards, decks, markers, battery) will be used on the flight day?
5. Lab time: when and where can we run E1 to E6 (two to three days)?

## 7. Proposed order

1. Lab preparation (section 3): firmware, logging script, safety test without propellers, calibration. Fix the configuration.
2. E1 and E2 (one session).
3. E3 (needs $x_{CoG}$ from E1 and the distances from E2).
4. E4 and E5 together on the same rig.
5. E6 (needs $I_{zz}$ from E3), E9 and E10 part A.
6. Update the simulation with the new values and rehearse E8 (and E7 option B) in simulation.
7. Flight day: E11 and E10 part B (motors off, about 20 min) while the arena is set up, then E8, then E7 option B if time allows.

---

## References

[^1]: J. Förster, *System Identification of the Crazyflie 2.0 Nano Quadrocopter*, B.Sc. thesis, ETH Zurich, 2015. [hdl.handle.net/20.500.11850/214143](https://hdl.handle.net/20.500.11850/214143)

[^2]: A. Gräfe, C. Scherer, W. Hönig, S. Trimpe, *How to Model Your Crazyflie Brushless*, ICRA 2026, [arXiv:2603.05944](https://arxiv.org/abs/2603.05944).

[^3]: Crazyflow / drone-models, University of Toronto, parameter set cf21B_500. [github.com/utiasDSL/drone-models](https://github.com/utiasDSL/drone-models)

[^4]: R. Busetto et al., *Nonlinear System Identification Nano-drone Benchmark*, 2025. [arXiv:2512.14450](https://arxiv.org/abs/2512.14450)

[^5]: Bitcraze, crazyflie-firmware source code, master branch of 16 December 2026, including tools/system_id. [github.com/bitcraze/crazyflie-firmware](https://github.com/bitcraze/crazyflie-firmware)

[^6]: Bitcraze, article on bidirectional DShot and RPM telemetry, 22 June 2026. [bitcraze.io/?p=14862](https://www.bitcraze.io/?p=14862)

[^7]: Bitcraze, Crazyflie 2.1 Brushless product page and datasheet. [bitcraze.io/products/crazyflie-2-1-brushless](https://www.bitcraze.io/products/crazyflie-2-1-brushless/)

[^8]: Crazyswarm2, version of 11 December 2026. [github.com/IMRCLab/crazyswarm2](https://github.com/IMRCLab/crazyswarm2)

[^9]: M. Jardin, E. Mueller, *Optimized Measurements of Unmanned-Air-Vehicle Mass Moment of Inertia with a Bifilar Pendulum*, Journal of Aircraft 46(3), 2009, 763-775.
