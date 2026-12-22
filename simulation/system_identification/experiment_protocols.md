# System Identification of the Crazyflie Brushless: System Definition and Experiment Protocols

**Status:** draft, For discussion with the advisor and the team.

**Goal:** define the model of the Crazyflie Brushless (CFB) that all our simulators use, list every parameter in it that we do not know yet, and give a step-by-step protocol for measuring each one.

**Main sources:**
- Förster 2015[^1]: the same kind of work for the older, brushed Crazyflie. We follow its methods.
- Gräfe et al. 2026[^2]: already identifies several Crazyflie Brushless parameters. Code: [CrazyflieBrushJAX](https://github.com/Data-Science-in-Mechanical-Engineering/CrazyflieBrushJAX).

**Abbreviations:**
1. CFB - Crazyflie Brushless.
2. CoG - center of gravity (center of mass).
3. ESC - electronic speed controller, the small board that drives each brushless motor.
4. IMU - inertial measurement unit: gyroscope and accelerometer.
5. Mocap - motion capture: cameras that track the drone's position and attitude.
6. ODE - ordinary differential equation. Our simple simulation solves the model as an ODE.
7. PMMA - acrylic (plexiglass).
8. T/W - thrust-to-weight ratio.

---

## 1. Summary

In total we need to identify 13 parameters, divided into three groups. Some of them are actually a few numbers, for example the inertia about the three axes, so counted one number at a time there are 18:

- **Body of the CFB (E0, E1)** - 9 numbers: m, L, CoG, Ixx, Iyy, Izz, and the products of inertia Ixy, Ixz, Iyz (usually negligible).
- **Motors (E2, E3)** - 7 numbers: thrust curve, command to rotor speed map K, yaw torque coefficient k, maximum thrust per motor $f_{max}\,$, battery voltage effect, motor time constant $\tau_{m}\,$ (rise and fall), and motor inertia $J_{m}\,$ (low priority).
- **Air (E4)** - 2 numbers: drag coefficients $K_{D_{\perp}}\,$ (horizontal) and $K_{D_{\parallel}}\,$ (vertical).

The most important for the controller are m, the inertia, the thrust curve and the motor time constant $\tau_{m}\,$. In our ODE simulation, raising $\tau_{m}\,$ from 50 ms to 80 ms already made the attitude loop unstable with the current gains.

E5 and E6 do not add new parameters: E5 checks the whole model in flight, and E6 measures sensor noise for the estimation team.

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

> [!NOTE]
> **Change from the first draft, following Lior's suggestion.** The first draft had one system with 17 states, where the rotor speeds Ω₁..Ω₄ were part of the state. We now split it into two connected subsystems, where the rotor speeds are the **output of the motors** and the **input of the rigid body**.
>
> **Why:**
> - **Cleaner identification.** Each subsystem is identified on its own, with its own experiments: the motors on the bench (E2, E3), the rigid body with E0, E1, E4 and E5. Errors in the motor model cannot leak into the body parameters, and the other way around.
> - **Smaller rigid-body model.** 13 states instead of 17, pure Newton-Euler physics.
> - **Easier to solve.** The motor time constant (about 50 ms) is much faster than the body dynamics, which makes the full 17-state ODE stiff.
>
> **What we keep:** for simulation and controller design the two subsystems are connected again, so the motor lag stays in the loop. This matters: in our ODE simulation, raising $\tau_{m}\,$ from 50 ms to 80 ms made the attitude controller unstable. A model that treats the rotor speeds as given inputs would never show this.
>
> **What it requires:** the rotor speeds must be **measured** in every experiment and flight where the rigid body is identified or validated (E4 option B, E5). See open question 1 (ESC telemetry).


```mermaid
flowchart LR
    in([ ]) -->|"u (motor commands)"| motor["Motor subsystem<br/><small>identified by E2, E3</small>"]
    motor -->|"Ω (rotor speeds)"| rb["Rigid-body subsystem<br/><small>identified by E0, E1, E4, validated by E5</small>"]
    rb -->|"p, v, q, ω"| out([ ])

    style in width:0px,height:0px,stroke:none,fill:none
    style out width:0px,height:0px,stroke:none,fill:none
```


### 2.1 Inputs, states, outputs

**Motor subsystem** (one per motor, the four are identical)

|                       | What                                                                                         | Size | Units                                                                                                                                                                      |
| --------------------- | -------------------------------------------------------------------------------------------- | ---- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Input** u           | Motor commands, one per motor                                                                | 4    | Unitless. Gräfe et al.[^2] uses u ∈ [0, 1], "proportional to the motor voltage". **To check in the firmware:** the exact command the brushless ESCs receive and its range. |
| **State**             | Rotor speeds Ω₁..Ω₄                                                                          | 4    | rad/s                                                                                                                                                                      |
| **Output**            | Rotor speeds Ω₁..Ω₄, and from them each rotor's thrust and yaw torque                        | 4    | rad/s, N, N·m                                                                                                                                                              |
| **Measured on bench** | Force and torque (load cell or scale), rotor speed (tachometer or ESC telemetry or encoders) | -    | N, N·m, rad/s                                                                                                                                                              |

**Rigid-body subsystem**

|                        | What                                                                                                          | Size               | Units                            |
| ---------------------- | ------------------------------------------------------------------------------------------------------------- | ------------------ | -------------------------------- |
| **Input**              | Rotor speeds Ω₁..Ω₄ (output of the motor subsystem)                                                           | 4                  | rad/s                            |
| **State** x            | Position p (world), velocity v (world), attitude q (quaternion, body → world), angular velocity ω (body)      | 3 + 3 + 4 + 3 = 13 | m, m/s, -, rad/s                 |
| **Measured outputs** y | Mocap: position and attitude. IMU: specific force and angular velocity.                                       | -                  | m, -, m/s², rad/s                |

Frames: world z up, body x forward, y left, z up. SI units, radians, quaternions (team norms).

### 2.2 Model

**Motor subsystem** (first order, as in Gräfe et al.[^2]):

$$\dot\Omega_i = \frac{K\,u_i - \Omega_i}{\tau_m}, \qquad f_i = F(\Omega_i), \qquad \tau_{f,i} = \tau_f(\Omega_i)$$

F is the thrust curve and $\tau_f$ the yaw (drag) torque curve of one rotor.

**Rigid-body subsystem** (Newton-Euler), with Ω₁..Ω₄ as inputs:

$$\dot{\mathbf p} = \mathbf v, \qquad m\dot{\mathbf v} = R\,\mathbf e_3 \sum_i F(\Omega_i) - m g\,\mathbf e_3 + \mathbf f_a$$
$$\dot{\mathbf q} = \tfrac12\,\mathbf q \otimes [0,\ \boldsymbol\omega], \qquad J\dot{\boldsymbol\omega} = \boldsymbol\tau - \boldsymbol\omega \times J\boldsymbol\omega$$

Torques from the four rotors (X configuration, arm offset a along x and y):

$$\tau_x = a(-f_1 - f_2 + f_3 + f_4), \quad \tau_y = a(-f_1 + f_2 + f_3 - f_4), \quad \tau_z = -\tau_{f,1} + \tau_{f,2} - \tau_{f,3} + \tau_{f,4}$$

Aerodynamic drag (simple model from Förster[^1], eq. 4.2):

$$\mathbf f_a = R\,K_{D}\,\Omega_\Sigma\,R^{T}\dot{\mathbf p}, \qquad K_{D} = \mathrm{diag}(K_{D_{\perp}}, K_{D_{\perp}}, K_{D_{\parallel}}), \qquad \Omega_\Sigma = \textstyle\sum_i |\Omega_i|$$

**Connected model (for simulation and control):** we feed the output $\Omega\,$ of the motor subsystem into the rigid body. Together they give the full 17-state model of the first draft.

### 2.3 Parameters

Motor subsystem: thrust curve, $K\,$, yaw torque, $f_{max}\,$, battery voltage effect, $\tau_{m}\,, J_{m}\,$. Rigid-body subsystem: $m$, geometry, center of mass, inertia, drag.

| Parameter | Symbol | Units | Brushed CF 2.0, Förster[^1] | CFB, Gräfe et al.[^2] | Our ODE sim now | Experiment |
| --- | --- | --- | --- | --- | --- | --- |
| Mass | $m$ | $\mathrm{kg}$ | $0.028$ | $0.040$ (no guards), $0.044$ (with guards) | $0.039$ | E0 |
| Arm geometry | $a$ or $\ell$ | $\mathrm{m}$ | - | $\ell = 0.0707$ ("width", definition to check) | $L = 0.050$ (center to motor) | E0 |
| Center of mass offset | $\mathbf r_G$ | $\mathrm{m}$ | - | not identified | $\mathbf 0$ | E0 |
| Inertia | $I_{xx},\ I_{yy},\ I_{zz}$ | $\mathrm{kg\,m^2}$ | $(1.66,\ 1.67,\ 2.93)\times 10^{-5}$ | $(1.8,\ 2.4,\ 3.0)\times 10^{-5}$ (no guards), fitted from flight | $(2.5,\ 2.5,\ 4.0)\times 10^{-5}$ | E1 |
| Products of inertia | $I_{xy},\ I_{xz},\ I_{yz}$ | $\mathrm{kg\,m^2}$ | $(0.83,\ 0.72,\ 1.80)\times 10^{-6}$ | not identified | $0$ | E1 |
| Thrust curve | $F(\Omega)$ or $f(u)$ | $\mathrm{N}$ | quadratic in $u$ (eq. 3.3) | cubic in $\Omega$ (eq. 9) | first-order lag on thrust, no curve | E2 |
| Rotor speed map | $K$ ($\Omega$ per unit command) | $\mathrm{rad/s}$ | linear in $u$ (eq. 3.4) | $K = 2.9\times 10^{3}$ | - | E2 |
| Yaw torque | $\tau_f(\Omega)$ or $k = \tau_f / f$ | $\mathrm{N\,m}$ or $\mathrm{m}$ | $k = 0.005965$ | cubic in $\Omega$ (eq. 10) | $k = 0.006$ | E2 |
| Max thrust per motor | $f_{max}$ | $\mathrm{N}$ | $\approx 0.15$ | not given ($T/W \approx 3$) | $0.25$ | E2 |
| Battery voltage effect | - | - | not studied | not modeled | - | E2 |
| Motor time constant | $\tau_m$ | $\mathrm{s}$ | first-order discrete transfer function $H(z)$ | $0.05$ (single value) | $0.05$ | E3 |
| Rise vs fall time constant | $\tau_{m,up},\ \tau_{m,down}$ | $\mathrm{s}$ | - | not separated | - | E3 |
| Motor inertia | $J_m$ | $\mathrm{kg\,m^2}$ | - | $0.5\times 10^{-7}$ | - | E3 / E5 |
| Drag | $K_{D_\perp},\ K_{D_\parallel}$ | $\mathrm{kg/rad}$ | $-9.18\times 10^{-7},\ -10.31\times 10^{-7}$ | not modeled | linear, $0.01\ \mathrm{N\,s/m}$ | E4 |

**What this tells us:** Gräfe et al.[^2] give most of the values for our drone, but we cannot use them as they are, for three reasons:
1. **Different configuration.** Their values are for their setup (guards or no guards, battery, no mocap markers). Guards alone change their inertia by almost 2×. Two units of the same model also differ a little.
2. **Some values were fitted, not measured.** The inertia was tuned until their simulation matched their flights. A fitted value can absorb other model errors, so it is not necessarily the true inertia.
3. **Some values are missing:** center of mass, products of inertia, rise vs fall time constant, battery voltage effect, drag.

So we measure everything directly on our drone and use the Gräfe et al.[^2] values as a cross-check: close values give confidence in both our method and the result, and large differences tell us where to look for a mistake or a configuration difference. Förster[^1] measured a different drone (the older brushed one), so we do not compare values with him. From Förster[^1] we take the **methods**, and a sense of the expected order of magnitude.

---

## 3. Protocol template

Every experiment below has the same sections: **Goal, Background, Equipment, Setup, Procedure, Data processing, Verification, Risks.**

---

## E0. Mass, geometry and center of mass

**Goal.** m to ±0.1 g. Arm geometry to ±0.5 mm. Center of mass to ±1 mm. Measured for **the exact flight configuration** (battery, mocap markers or marker deck, propeller guards if used, any other deck).

**Background.** Every other experiment depends on these values. Gräfe et al.[^2] shows that guards alone change the mass by 4 g and the inertia by up to 2×, so the configuration must be fixed first.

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

**Background.** Förster[^1] (chapter 2) compared three methods and chose the pendulum because it is simple and accurate. A body swinging about an axis has a period that depends on its inertia about that axis. With small angles the linearized motion is

$$I_a\ddot\varphi = -mgr\,\varphi - M_{fr}\dot\varphi, \qquad I_a = \frac{mgr}{\omega_0^2}$$

where r is the distance from the axis to the center of mass and ω₀ comes from the measured swinging. The parallel axis theorem then moves the result to the center of mass. Measuring about 6 axes (x, y, z and three diagonal axes) gives the full inertia matrix by solving 6 linear equations (Förster[^1] eq. 2.2).

Gräfe et al.[^2] instead fitted the inertia by matching simulated and real flight trajectories. That is a good cross-check but not a direct measurement.

**Option A, as in Förster[^1]:** horizontal axis on a ball bearing and an encoder, with a 3D printed mounting cube that holds the drone in 6 orientations.
**Option B, simpler (proposed):** bifilar pendulum. Hang the drone from two parallel threads of length L, distance D apart, symmetric about the center of mass. Twist it slightly about the vertical axis and let it oscillate. Then

$$I = \frac{m g D^2 T^2}{16\pi^2 L}$$

Hang the drone in three orientations to get Izz, Ixx, Iyy. No encoder needed: the period can be measured with a phone camera (slow motion) or with mocap. Trifilar (three threads) is more stable and works the same way.

**Equipment.** Option B: thin fishing line, a rigid top bar, a ruler, a phone camera with slow motion or the mocap system, a light 3D printed or cardboard holder for the side orientations. Option A: encoder, ball bearing, aluminium frame, 3D printed cube (as in Förster[^1]).

**Setup.** Measure L and D to ±1 mm. Make sure the threads are vertical and the center of mass is exactly between them (use E0).

**Procedure.**
1. Mount the drone for rotation about z. Twist by about 10° (small angle) and release.
2. Record at least 20 periods. Repeat 5 times.
3. Repeat for x and y (drone hanging on its side in the holder).
4. Measure the holder alone the same way and subtract its inertia.

**Data processing.** Measure T from the time of 20 periods (less timing error than single periods). Compute I with the formula above. Subtract the holder. Report mean ± std. Optionally fit a damped sine (as in Förster[^1]) to also get friction.

**Verification.** As in Förster[^1], section 2.6: build a test body with known, easy-to-compute inertia (for example a PMMA or aluminium cuboid with mass close to the drone), measure it with the same rig, and compare to the formula I = m(a² + b²)/12. The error on the test body is the error of the method. Also compare with Gräfe et al.[^2].

**Risks.** Large angles (keep below about 15°). Swinging instead of twisting (release gently). Threads that stretch. Air drag on the guards (record with and without guards).

---

## E2. Static motor maps

**Goal.** For one motor at a time: command → thrust, command → rotor speed, thrust → yaw torque, over the full command range. Also the effect of battery voltage.

**Background.** The controller computes thrust in newtons, but the motors receive a command. The mixer needs the map between them. Förster[^1] (section 3.3) measured each map at steady state: send a constant command, wait about 10 s, average the force. The load cell signal is very noisy (rotor vibration), so averaging over the steady part is the key. Förster[^1] used **two opposite motors** together to double the signal and improve the signal-to-noise ratio. Gräfe et al.[^2] measured thrust and torque as functions of rotor speed on a test bed built from a scale and a rotating arm, and fitted cubic polynomials.

Battery voltage is not modeled in Gräfe et al.[^2], but since the command is proportional to motor voltage, the same command should give less thrust on a weaker battery. This matters because flights on the flight day will be at different battery levels.

Only thrust and yaw torque need to be measured. A single rotor produces just two things: a thrust force along its shaft and a reaction torque around its shaft. The roll and pitch torques are not a separate motor property: they come from thrust acting at the end of the arm (torque = thrust × arm offset), so they follow from the thrust curve here and the geometry from E0.

> [!WARNING]
> **We do not have a load cell in the lab** (22.12.2026). Option C below is our main plan. Options A and B stay in case we can borrow one.

**Equipment.** Option A: 6-axis force/torque sensor (load cell), as in Förster[^1]. Option B: precision scale with the drone mounted upside down or on an arm, as in Gräfe et al.[^2] and in the Förster[^1] verification (section 3.3.1, figure 3.8). Rotor speed: the ESC telemetry, if the firmware can log it (**to check**), or an optical tachometer with reflective tape on both blades (divide the reading by 2, Förster[^1] eq. 3.2). Lab power supply or a set of batteries at known voltage. A firmware or cflib script that sets a constant command on chosen motors.

**Setup.** Mount the drone rigidly, **away from the table and the scale** to avoid ground effect, as Förster[^1] found in its verification. Log the battery voltage with the onboard log.

**Option C, without a load cell (main plan).** Only a precision scale and simple parts:

*C1. Thrust: drone on a tall stand on the scale.*
1. Fix the drone firmly on top of a light, tall stand (for example a 15 to 20 cm tube or a 3D printed tower), with tape or zip ties. Put the stand on a precision scale (0.01 g resolution, 200 to 500 g capacity).
2. Keep the propellers at least 3 propeller diameters away from the scale, the table and any wall, to avoid ground effect.
3. Make sure the stand and the drone together weigh more than the total thrust, so the drone does not lift off.
4. Zero the scale with the motors off. Running the motors lifts the drone, so the reading drops: $f = (r_{off} - r_{on})\,g$, where r is the scale reading in kg.

*C2. Yaw torque: lever on the scale.*
1. Mount the drone on a vertical pivot that turns with low friction (a small ball bearing or a lazy-Susan bearing), so it can only rotate about the body z axis.
2. Attach a light, rigid rod sticking out sideways, with a known length r from the pivot (for example 20 cm, to get a readable force from a small torque).
3. Let the end of the rod rest on a small post on the scale. Run the motor pair in the direction that pushes the rod down.
4. The reaction torque presses the rod on the scale: $\tau_z = F_{scale}\,r$.

*C2 alternative, no scale:* on the same pivot without the rod, spin up the diagonal pair and log the onboard gyro. Then $\tau_z = (I_{zz} + I_{pivot})\,\dot\omega_z$. This needs $I_{zz}$ from E1 first.

*Rotor speed* cannot be measured with a scale: use ESC telemetry if the firmware can log it, or an optical tachometer.

*Check:* run a single motor in C1 with the stand under the drone's center. The scale then also feels the roll or pitch torque, which should equal thrust × arm offset (a check on the geometry).

**Procedure.**
1. Start logging (force/torque or scale reading, command, rotor speed, battery voltage). With Option C, run the thrust sweep on the C1 stand and the yaw torque sweep on the C2 pivot separately.
2. Set a constant command on two opposite motors. Wait about 10 s.
3. Set the command to 0. Stop logging.
4. Repeat from 0 to full command in at least 20 equal steps. Then repeat the whole sweep downward (checks for hysteresis).
5. Repeat for the other pair of motors.
6. Repeat the full sweep at 3 battery levels (for example full, middle, near empty) or with a power supply at 3 voltages.

**Data processing.** For each step, average the force, torque and rotor speed over the steady part. With Option C: thrust from C1, $f = (r_{off} - r_{on})\,g$, and yaw torque from C2, $\tau_z = F_{scale}\,r$. Fit: thrust vs command (quadratic, Förster[^1]), thrust vs rotor speed (cubic, Gräfe et al.[^2]), torque vs thrust (linear, gives k), rotor speed vs command (linear, gives K). Then fit the battery voltage effect, for example thrust as a function of command × voltage.

**Verification.** Förster[^1] verified the load cell with a scale. We can do the opposite. Also: the command that gives 4 × thrust = m·g must match the hover command seen in flight (E5).

**Risks.** Propeller hitting the stand. Motor heating at high command (pause between steps). Ground effect. Loose mount (vibration). Safety: tie the drone down well, wear glasses.

---

## E3. Motor dynamics

**Goal.** Motor time constant $\tau_{m}\,$, separately for speeding up and slowing down, and any pure delay.

**Background.** How fast a motor reaches a new speed directly limits the attitude controller. In our ODE simulation, changing $\tau_{m}\,$ from 50 ms to 80 ms made the attitude loop unstable with the current gains. Gräfe et al.[^2] found $\tau_{m}\,$ = 50 ms for the CFB, measuring rotor speed with an infrared sensor and reflective band under the propeller. Förster[^1] (section 3.4) used sinusoidal inputs at many frequencies and fitted a first-order discrete transfer function. Förster[^1] also reports a problem with time synchronization: the radio latency (about 57 ms round trip) was in the same order as the motor time constant and could not be fully removed.

**Proposed improvement.** Log the command and the rotor speed **on the drone** (same clock, firmware log), not through the radio. This removes the synchronization problem from Förster[^1].

**Equipment.** As in E2, plus fast logging (at least 500 Hz). Rotor speed from ESC telemetry if available, otherwise an infrared sensor deck as in Gräfe et al.[^2].

**Without a load cell.** A kitchen or pocket scale **cannot** be used here: it filters its reading and updates only a few times per second, while $\tau_{m}\,$ is about 50 ms. Options, from best to simplest:
1. **ESC telemetry** logged on the drone (best: no extra hardware, same clock as the command).
2. **Phone microphone.** A spinning propeller hums at its blade-pass frequency (number of blades × revolutions per second). A spectrogram of the recording gives rotor speed over time. Cheap, but must be tested before we rely on it, and the recording must be synchronized with the command (for example with an LED flash or a short motor pulse at the start).
3. **Cheap load cell kit** (1 kg load cell, HX711 board, Arduino). Fine for E2, but it samples at most about 80 Hz, only about 4 samples per $\tau_{m}\,$, so borderline for E3.

A phone slow-motion video is not fast enough: at about 450 revolutions per second the blades turn many times between frames.

**Procedure.**
1. Steps: from a middle command, step up by +20 % and hold 1 s, step down back and hold 1 s. Repeat 10 times. Repeat at 3 different base commands.
2. Optional, as in Förster[^1]: sinusoidal commands around the hover command at 10 or more frequencies, from about 0.5 Hz to 20 Hz.

**Data processing.** Fit Ω(t) = Ω_end + (Ω_start − Ω_end)·e^(−(t − t_d)/$\tau_{m}\,$) to each step. Report $\tau_{m,up}\,$, $\tau_{m,down}\,$ and the delay t_d. For the sine option, compute gain and phase at each frequency and fit a first-order model.

**Verification.** Simulate the identified model with the measured command and compare with the measured rotor speed (as in Förster[^1], section 3.4.5).

**Risks.** Logging rate too low for a 50 ms time constant (need at least 10 samples per $\tau_{m}\,$). Vibration noise on the force signal: use rotor speed, not force, for the dynamics.

---

## E4. Aerodynamic drag

**Goal.** Drag coefficients $K_{D_{\perp}}\,$ (horizontal) and $K_{D_{\parallel}}\,$ (vertical) of the simple model in section 2.2.

**Background.** Förster[^1] (chapter 4) tried to fit drag from flight data with Vicon, but rejected it because the brushed Crazyflie was too small to carry enough markers. Instead it blew air on the drone mounted on the load cell, with a fan, a tube, a funnel and a honeycomb to make the flow even, at 3 angles and 5 wind speeds, for 7 motor commands (112 runs). Gräfe et al.[^2] does not model aerodynamic drag.

**Option A, bench, as in Förster[^1]:** wind generator + load cell + anemometer.
**Option B, arena (proposed):** the CFB is heavier and can carry a marker deck, so the flight-based method that Förster[^1] could not use may work now. Fly straight passes at constant speeds (for example 0.5, 1.0, 1.5 m/s) in x, y and z. From mocap (position, attitude) and the onboard log (measured rotor speeds → thrust via the E2 thrust curve), compute f_a from section 2.2 and fit $K_{D_{\perp}}\,$ and $K_{D_{\parallel}}\,$ by least squares.

**Equipment.** A: fan, tube, honeycomb, anemometer, load cell. B: arena, mocap, marker deck, flight scripts.

**Procedure (B).**
1. Rehearse the flight script in simulation first.
2. Fly each speed and direction 3 times. Log mocap and onboard data.

**Data processing.** Numerically differentiate the mocap position (with filtering), use the E2 thrust map, solve least squares for $K_{D_{\perp}}\,$ and $K_{D_{\parallel}}\,$.

**Verification.** Predict the tilt angle needed to hold a constant horizontal speed and compare with the measured tilt.

**Risks.** Option B uses arena time, which is limited. Noise from differentiating position. Option A needs building a wind generator.

---

## E5. Validation flights (flight day)

**Goal.** Check that the identified model predicts real flight. No new parameters.

**Procedure.** In every flight, log the motor commands and the rotor speeds (needed as inputs to the rigid-body model, see section 2).
1. Hover 30 s: compare the hover command with E2 and the mass from E0.
2. Position steps of 0.5 m in x and z: compare with the simulation step response.
3. Yaw step (as in Gräfe et al.[^2]): checks Izz and the yaw torque map together.
4. Optional, as in Gräfe et al.[^2]: short roll and pitch maneuvers to cross-check Ixx and Iyy.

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
| Precision scale (0.01 g, 200 to 500 g capacity) | E0, E2 options B and C | ? |
| Caliper | E0, E1 | ? |
| Thread, top bar, holder for side orientations | E1 | to build |
| Test body with known inertia | E1 verification | to build |
| Phone with slow motion, or mocap | E1 | ? |
| 6-axis load cell, or thrust stand | E2 A, E3, E4 A | **no**, can we borrow one? |
| Tall light stand for the drone | E2 C1 | to build (tube or 3D print) |
| Low-friction pivot (small bearing) and a rigid rod of known length | E2 C2 | to build |
| Load cell kit (1 kg cell, HX711, Arduino) | E2, maybe E3 | optional, cheap to buy |
| Phone (microphone, for rotor speed from sound) | E2, E3 | yes, to test |
| Optical tachometer / IR sensor deck / ESC telemetry | E2, E3 | ? |
| Lab power supply or several batteries | E2 | ? |
| Fan, tube, honeycomb, anemometer | E4 A | to build |
| Mocap arena and marker deck | E4 B, E5 | flight day |

## 5. Open questions

1. What exact command do the CFB brushless ESCs receive, and can the firmware log rotor speed (ESC telemetry)? This is now critical: with the two-subsystem model, the rotor speeds are the inputs of the rigid body, so we need them in flight (E4 option B, E5).
2. Which equipment is available in the lab? We know there is no load cell. Is there a precision scale or a tachometer, and can we borrow a load cell from another lab?
3. Can we reuse Gräfe et al.'s[^2] values and only verify them, or should we measure everything ourselves?
4. Which flight configuration (guards, marker deck, battery) will be used on the flight day?
5. Bench time: when and where can we run E0 to E3?

## 6. Proposed order

1. E0 (one session). Fix the configuration.
2. E2 and E3 together on the same stand.
3. E1 (needs E0's center of mass).
4. Update the simulation with the new values and rehearse E5 (and E4 B) in simulation.
5. Flight day: E5, then E4 B if time allows.

---

## References

[^1]: J. Förster, *System Identification of the Crazyflie 2.0 Nano Quadrocopter*, B.Sc. thesis, ETH Zurich, 2015.

[^2]: A. Gräfe, C. Scherer, W. Hönig, S. Trimpe, *How to Model Your Crazyflie Brushless*, ICRA 2026, [arXiv:2603.05944](https://arxiv.org/abs/2603.05944).
