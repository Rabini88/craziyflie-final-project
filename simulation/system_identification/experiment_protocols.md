# System Identification of the Crazyflie Brushless: System Definition and Experiment Protocols

**Status:** draft v0.1 (21.12.2026), Nadav. For discussion with the advisor and the team.

**Goal:** define the model of the Crazyflie Brushless (CFB) that all our simulators use, list every parameter in it that we do not know yet, and give a step-by-step protocol for measuring each one.

**Main sources:**
- [F] J. Förster, *System Identification of the Crazyflie 2.0 Nano Quadrocopter*, B.Sc. thesis, ETH Zurich, 2015. Same kind of work for the older, brushed Crazyflie. We follow its methods.
- [G] A. Gräfe, C. Scherer, W. Hönig, S. Trimpe, *How to Model Your Crazyflie Brushless*, ICRA 2026, [arXiv:2603.05944](https://arxiv.org/abs/2603.05944). Already identifies several CFB parameters. Code: [CrazyflieBrushJAX](https://github.com/Data-Science-in-Mechanical-Engineering/CrazyflieBrushJAX).

---

## 1. Summary

| # | Experiment | Parameters | Where | Main equipment | Priority |
| --- | --- | --- | --- | --- | --- |
| E0 | Mass, geometry, center of mass | m, arm geometry, CoG | Lab bench | Scale, caliper, string | High (easy, needed by everything) |
| E1 | Pendulum | Ixx, Iyy, Izz (and products of inertia) | Lab bench | Pendulum rig, timing (camera / encoder / mocap) | High |
| E2 | Static motor maps | command → thrust, command → rotor speed, thrust → torque, battery voltage effect | Lab bench | Thrust stand or load cell, tachometer | High |
| E3 | Motor dynamics | motor time constant (rise and fall), delay | Lab bench | Same as E2, fast logging | High |
| E4 | Aerodynamic drag | drag coefficients | Bench (wind) or arena (flight) | Fan + load cell, or mocap | Medium |
| E5 | Validation flights | none new: checks the full model | Arena (flight day) | Mocap | High |
| E6 | Sensor noise (for the estimation team) | IMU noise and bias | Lab bench | The drone itself | Low (optional) |

**Bench vs. arena.** The flight arena is borrowed for one or two days only and cannot be repeated (project spec). So everything that can be done on a bench (E0 to E3, E6) is done there, early and repeatably. Arena time is kept for what really needs flight: E5, and E4 if we choose the flight-based method.

---

## 2. System definition

### 2.1 Inputs, states, outputs

| | What | Size | Units |
| --- | --- | --- | --- |
| **Input** u | Motor commands, one per motor | 4 | Unitless. [G] uses u ∈ [0, 1], "proportional to the motor voltage". **To check in the firmware:** the exact command the brushless ESCs receive and its range. |
| **State** x | Position p (world), velocity v (world), attitude q (quaternion, body → world), angular velocity ω (body), rotor speeds Ω₁..Ω₄ | 3 + 3 + 4 + 3 + 4 = 17 | m, m/s, -, rad/s, rad/s |
| **Measured outputs** y | Mocap: position and attitude. IMU: specific force and angular velocity. On the bench: force/torque, rotor speed. | - | m, -, m/s², rad/s, N, N·m, rad/s |

Frames: world z up, body x forward, y left, z up. SI units, radians, quaternions (team norms).

### 2.2 Model

Rigid body (Newton-Euler):

$$\dot{\mathbf p} = \mathbf v, \qquad m\dot{\mathbf v} = R\,\mathbf e_3 \sum_i f_i(\Omega_i) - m g\,\mathbf e_3 + \mathbf f_a$$

$$\dot{\mathbf q} = \tfrac12\,\mathbf q \otimes [0,\ \boldsymbol\omega], \qquad J\dot{\boldsymbol\omega} = \boldsymbol\tau - \boldsymbol\omega \times J\boldsymbol\omega$$

Torques from the four rotors (X configuration, arm offset a along x and y):

$$\tau_x = a(-f_1 - f_2 + f_3 + f_4), \quad \tau_y = a(-f_1 + f_2 + f_3 - f_4), \quad \tau_z = -\tau_{f,1} + \tau_{f,2} - \tau_{f,3} + \tau_{f,4}$$

Motors (first order, as in [G]):

$$\dot\Omega_i = \frac{K\,u_i - \Omega_i}{T}, \qquad f_i = F(\Omega_i), \qquad \tau_{f,i} = \tau_f(\Omega_i)$$

Aerodynamic drag (simple model from [F], eq. 4.2):

$$\mathbf f_a = R\,K_{aero}\,\Omega_\Sigma\,R^{\top}\dot{\mathbf p}, \qquad K_{aero} = \mathrm{diag}(\kappa_\perp, \kappa_\perp, \kappa_\parallel), \qquad \Omega_\Sigma = \textstyle\sum_i |\Omega_i|$$

### 2.3 Parameters

| Parameter | Symbol | Units | Brushed CF 2.0 [F] | CFB [G] | Our ODE sim now | Experiment |
| --- | --- | --- | --- | --- | --- | --- |
| Mass | m | kg | 0.028 | 0.040 (no guards), 0.044 (with guards) | 0.039 | E0 |
| Arm geometry | a or ℓ | m | - | ℓ = 0.0707 ("width", definition to check) | L = 0.050 (center to motor) | E0 |
| Center of mass offset | r_G | m | - | not identified | 0 | E0 |
| Inertia | Ixx, Iyy, Izz | kg·m² | 1.66e-5, 1.67e-5, 2.93e-5 | 1.8e-5, 2.4e-5, 3.0e-5 (no guards), fitted from flight | 2.5e-5, 2.5e-5, 4.0e-5 | E1 |
| Products of inertia | Ixy, Ixz, Iyz | kg·m² | 0.83e-6, 0.72e-6, 1.80e-6 | not identified | 0 | E1 |
| Thrust curve | F(Ω) or f(cmd) | N | quadratic in cmd (eq. 3.3) | cubic in Ω (eq. 9) | linear lag on thrust | E2 |
| Rotor speed map | K (Ω per command) | rad/s | linear in cmd (eq. 3.4) | K = 2.9e3 rad/s | - | E2 |
| Yaw torque | τ_f(Ω) or k = τ/f | N·m or m | k = 0.005965 m | cubic in Ω (eq. 10) | k = 0.006 m | E2 |
| Max thrust per motor | f_max | N | ≈ 0.15 | not given (T/W ≈ 3) | 0.25 | E2 |
| Battery voltage effect | - | - | not studied | not modeled | - | E2 |
| Motor time constant | T | s | first-order discrete TF, H(z) | 0.05 (single value) | 0.05 | E3 |
| Rise vs fall time constant | T_up, T_down | s | - | not separated | - | E3 |
| Motor inertia | J_m | kg·m² | - | 0.5e-7 | - | E3 / E5 |
| Drag | κ⊥, κ∥ | kg/rad | -9.18e-7, -10.31e-7 | not modeled | linear, 0.01 N·s/m | E4 |

**What this tells us:** [G] already gives most CFB values, but some were fitted from flight data instead of measured directly (inertia), and some are missing (center of mass, products of inertia, rise vs fall time constant, battery voltage effect, drag). Our protocol measures all of them directly and uses the [G] values as a cross-check.

---

## 3. Protocol template

Every experiment below has the same sections: **Goal, Background, Equipment, Setup, Procedure, Data processing, Verification, Risks.**

---

## E0. Mass, geometry and center of mass

**Goal.** m to ±0.1 g. Arm geometry to ±0.5 mm. Center of mass to ±1 mm. Measured for **the exact flight configuration** (battery, mocap markers or marker deck, propeller guards if used, any other deck).

**Background.** Every other experiment depends on these values. [G] shows that guards alone change the mass by 4 g and the inertia by up to 2×, so the configuration must be fixed first.

**Equipment.** Scale with 0.01 g resolution. Caliper. Thin string, a hook or clamp, a plumb line, a phone camera.

**Setup.** Decide and write down the flight configuration. Use it in E0 to E5.

**Procedure.**
1. Weigh the full drone 5 times (take it off and put it back each time). Also weigh the battery, the guards and the marker parts on their own.
2. Measure motor-to-motor distances (both diagonals and the four sides) with the caliper, at the motor shafts.
3. Center of mass: hang the drone by a string from one point on its frame, take a photo from above with the plumb line visible. Repeat from a second, different point. The center of mass is where the two vertical lines cross. Do a third point as a check. For the vertical (z) position, repeat with the drone hanging on its side.

**Data processing.** Mean and standard deviation of the mass. Arm offset a = (motor-to-motor diagonal)/2 × 0.707. Center of mass from the photo lines.

**Verification.** Sum of the part masses equals the full mass. Third hanging point passes through the found center of mass.

**Risks.** Changing the configuration later (new battery, new deck) invalidates the results. Write the configuration in the data file name.

---

## E1. Moments of inertia (pendulum)

**Goal.** Ixx, Iyy, Izz to about ±5 %. Products of inertia if time allows.

**Background.** [F] (chapter 2) compared three methods and chose the pendulum because it is simple and accurate. A body swinging about an axis has a period that depends on its inertia about that axis. With small angles the linearized motion is

$$I_a\ddot\varphi = -mgr\,\varphi - M_{fr}\dot\varphi, \qquad I_a = \frac{mgr}{\omega_0^2}$$

where r is the distance from the axis to the center of mass and ω₀ comes from the measured swinging. The parallel axis theorem then moves the result to the center of mass. Measuring about 6 axes (x, y, z and three diagonal axes) gives the full inertia matrix by solving 6 linear equations ([F] eq. 2.2).

[G] instead fitted the inertia by matching simulated and real flight trajectories. That is a good cross-check but not a direct measurement.

**Option A, as in [F]:** horizontal axis on a ball bearing and an encoder, with a 3D printed mounting cube that holds the drone in 6 orientations.
**Option B, simpler (proposed):** bifilar pendulum. Hang the drone from two parallel threads of length L, distance D apart, symmetric about the center of mass. Twist it slightly about the vertical axis and let it oscillate. Then

$$I = \frac{m g D^2 T^2}{16\pi^2 L}$$

Hang the drone in three orientations to get Izz, Ixx, Iyy. No encoder needed: the period can be measured with a phone camera (slow motion) or with mocap. Trifilar (three threads) is more stable and works the same way.

**Equipment.** Option B: thin fishing line, a rigid top bar, a ruler, a phone camera with slow motion or the mocap system, a light 3D printed or cardboard holder for the side orientations. Option A: encoder, ball bearing, aluminium frame, 3D printed cube (as in [F]).

**Setup.** Measure L and D to ±1 mm. Make sure the threads are vertical and the center of mass is exactly between them (use E0).

**Procedure.**
1. Mount the drone for rotation about z. Twist by about 10° (small angle) and release.
2. Record at least 20 periods. Repeat 5 times.
3. Repeat for x and y (drone hanging on its side in the holder).
4. Measure the holder alone the same way and subtract its inertia.

**Data processing.** Measure T from the time of 20 periods (less timing error than single periods). Compute I with the formula above. Subtract the holder. Report mean ± std. Optionally fit a damped sine (as in [F]) to also get friction.

**Verification.** As in [F], section 2.6: build a test body with known, easy-to-compute inertia (for example a PMMA or aluminium cuboid with mass close to the drone), measure it with the same rig, and compare to the formula I = m(a² + b²)/12. The error on the test body is the error of the method. Also compare with [G].

**Risks.** Large angles (keep below about 15°). Swinging instead of twisting (release gently). Threads that stretch. Air drag on the guards (record with and without guards).

---

## E2. Static motor maps

**Goal.** For one motor at a time: command → thrust, command → rotor speed, thrust → yaw torque, over the full command range. Also the effect of battery voltage.

**Background.** The controller computes thrust in newtons, but the motors receive a command. The mixer needs the map between them. [F] (section 3.3) measured each map at steady state: send a constant command, wait about 10 s, average the force. The load cell signal is very noisy (rotor vibration), so averaging over the steady part is the key. [F] used **two opposite motors** together to double the signal and improve the signal-to-noise ratio. [G] measured thrust and torque as functions of rotor speed on a test bed built from a scale and a rotating arm, and fitted cubic polynomials.

Battery voltage is not modeled in [G], but since the command is proportional to motor voltage, the same command should give less thrust on a weaker battery. This matters because flights on the flight day will be at different battery levels.

**Equipment.** Option A: 6-axis force/torque sensor (load cell), as in [F]. Option B: precision scale with the drone mounted upside down or on an arm, as in [G] and in the [F] verification (section 3.3.1, figure 3.8). Rotor speed: the ESC telemetry, if the firmware can log it (**to check**), or an optical tachometer with reflective tape on both blades (divide the reading by 2, [F] eq. 3.2). Lab power supply or a set of batteries at known voltage. A firmware or cflib script that sets a constant command on chosen motors.

**Setup.** Mount the drone rigidly, **away from the table and the scale** to avoid ground effect, as [F] found in its verification. Log the battery voltage with the onboard log.

**Procedure.**
1. Start logging (force/torque, command, rotor speed, battery voltage).
2. Set a constant command on two opposite motors. Wait about 10 s.
3. Set the command to 0. Stop logging.
4. Repeat from 0 to full command in at least 20 equal steps. Then repeat the whole sweep downward (checks for hysteresis).
5. Repeat for the other pair of motors.
6. Repeat the full sweep at 3 battery levels (for example full, middle, near empty) or with a power supply at 3 voltages.

**Data processing.** For each step, average the force, torque and rotor speed over the steady part. Fit: thrust vs command (quadratic, [F]), thrust vs rotor speed (cubic, [G]), torque vs thrust (linear, gives k), rotor speed vs command (linear, gives K). Then fit the battery voltage effect, for example thrust as a function of command × voltage.

**Verification.** [F] verified the load cell with a scale. We can do the opposite. Also: the command that gives 4 × thrust = m·g must match the hover command seen in flight (E5).

**Risks.** Propeller hitting the stand. Motor heating at high command (pause between steps). Ground effect. Loose mount (vibration). Safety: tie the drone down well, wear glasses.

---

## E3. Motor dynamics

**Goal.** Motor time constant T, separately for speeding up and slowing down, and any pure delay.

**Background.** How fast a motor reaches a new speed directly limits the attitude controller. In our ODE simulation, changing T from 50 ms to 80 ms made the attitude loop unstable with the current gains. [G] found T = 50 ms for the CFB, measuring rotor speed with an infrared sensor and reflective band under the propeller. [F] (section 3.4) used sinusoidal inputs at many frequencies and fitted a first-order discrete transfer function. [F] also reports a problem with time synchronization: the radio latency (about 57 ms round trip) was in the same order as the motor time constant and could not be fully removed.

**Proposed improvement.** Log the command and the rotor speed **on the drone** (same clock, firmware log), not through the radio. This removes the synchronization problem from [F].

**Equipment.** As in E2, plus fast logging (at least 500 Hz). Rotor speed from ESC telemetry if available, otherwise an infrared sensor deck as in [G].

**Procedure.**
1. Steps: from a middle command, step up by +20 % and hold 1 s, step down back and hold 1 s. Repeat 10 times. Repeat at 3 different base commands.
2. Optional, as in [F]: sinusoidal commands around the hover command at 10 or more frequencies, from about 0.5 Hz to 20 Hz.

**Data processing.** Fit Ω(t) = Ω_end + (Ω_start − Ω_end)·e^(−(t − t_d)/T) to each step. Report T_up, T_down and the delay t_d. For the sine option, compute gain and phase at each frequency and fit a first-order model.

**Verification.** Simulate the identified model with the measured command and compare with the measured rotor speed (as in [F], section 3.4.5).

**Risks.** Logging rate too low for a 50 ms time constant (need at least 10 samples per T). Vibration noise on the force signal: use rotor speed, not force, for the dynamics.

---

## E4. Aerodynamic drag

**Goal.** Drag coefficients κ⊥ (horizontal) and κ∥ (vertical) of the simple model in section 2.2.

**Background.** [F] (chapter 4) tried to fit drag from flight data with Vicon, but rejected it because the brushed Crazyflie was too small to carry enough markers. Instead it blew air on the drone mounted on the load cell, with a fan, a tube, a funnel and a honeycomb to make the flow even, at 3 angles and 5 wind speeds, for 7 motor commands (112 runs). [G] does not model aerodynamic drag.

**Option A, bench, as in [F]:** wind generator + load cell + anemometer.
**Option B, arena (proposed):** the CFB is heavier and can carry a marker deck, so the flight-based method that [F] could not use may work now. Fly straight passes at constant speeds (for example 0.5, 1.0, 1.5 m/s) in x, y and z. From mocap (position, attitude) and the onboard log (commands → thrust via E2), compute f_a from section 2.2 and fit κ⊥ and κ∥ by least squares.

**Equipment.** A: fan, tube, honeycomb, anemometer, load cell. B: arena, mocap, marker deck, flight scripts.

**Procedure (B).**
1. Rehearse the flight script in simulation first.
2. Fly each speed and direction 3 times. Log mocap and onboard data.

**Data processing.** Numerically differentiate the mocap position (with filtering), use the E2 thrust map, solve least squares for κ.

**Verification.** Predict the tilt angle needed to hold a constant horizontal speed and compare with the measured tilt.

**Risks.** Option B uses arena time, which is limited. Noise from differentiating position. Option A needs building a wind generator.

---

## E5. Validation flights (flight day)

**Goal.** Check that the identified model predicts real flight. No new parameters.

**Procedure.**
1. Hover 30 s: compare the hover command with E2 and the mass from E0.
2. Position steps of 0.5 m in x and z: compare with the simulation step response.
3. Yaw step (as in [G]): checks Izz and the yaw torque map together.
4. Optional, as in [G]: short roll and pitch maneuvers to cross-check Ixx and Iyy.

**Data processing.** Run the same commands in the simulation with the identified parameters. Report the error between simulated and measured trajectories. This is the "sim vs. reality" gap the project is about.

**Risks.** One-day arena. Plan the order, rehearse in simulation, prepare spare batteries and propellers.

---

## E6. Sensor noise (optional, for the estimation team)

**Goal.** IMU noise and bias, to give the EKF realistic Q and R values.

**Procedure.** Drone at rest on a table, motors off: log gyro and accelerometer at the highest rate for 10 minutes. Repeat with motors spinning at hover command on the bench (vibration noise).

**Data processing.** Standard deviation, mean (bias), and if time allows an Allan variance plot.

---

## 4. Equipment list

| Item | For | Do we have it? |
| --- | --- | --- |
| Precision scale (0.01 g) | E0, E2 option B | ? |
| Caliper | E0, E1 | ? |
| Thread, top bar, holder for side orientations | E1 | to build |
| Test body with known inertia | E1 verification | to build |
| Phone with slow motion, or mocap | E1 | ? |
| 6-axis load cell, or thrust stand | E2, E3, E4 A | ? |
| Optical tachometer / IR sensor deck / ESC telemetry | E2, E3 | ? |
| Lab power supply or several batteries | E2 | ? |
| Fan, tube, honeycomb, anemometer | E4 A | to build |
| Mocap arena and marker deck | E4 B, E5 | flight day |

## 5. Open questions

1. What exact command do the CFB brushless ESCs receive, and can the firmware log rotor speed (ESC telemetry)?
2. Which equipment is available in the lab (load cell, tachometer, scale)?
3. Can we reuse [G]'s values and only verify them, or should we measure everything ourselves?
4. Which flight configuration (guards, marker deck, battery) will be used on the flight day?
5. Bench time: when and where can we run E0 to E3?

## 6. Proposed order

1. E0 (one session). Fix the configuration.
2. E2 and E3 together on the same stand.
3. E1 (needs E0's center of mass).
4. Update the simulation with the new values and rehearse E5 (and E4 B) in simulation.
5. Flight day: E5, then E4 B if time allows.
