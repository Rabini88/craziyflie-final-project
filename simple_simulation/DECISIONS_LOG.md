# Decisions Log — Basic Crazyflie Simulator with Geometric (SE(3)) Control

Started 2026-11-13. Original design notes are summarised in this log (D0-D8).

## Sources (short names used throughout code and this log)

| Short name | Reference |
|---|---|
| **Lee2010** | T. Lee, M. Leok, N. H. McClamroch, "Geometric tracking control of a quadrotor UAV on SE(3)", IEEE CDC 2010 (IEEE; not redistributed here) |
| **Graefe2026** | A. Gräfe, C. Scherer, W. Hönig, S. Trimpe, "How to Model Your Crazyflie Brushless", ICRA 2026, arXiv:2603.05944 |
| **Forster2015** | J. Förster, "System Identification of the Crazyflie 2.0 Nano Quadrocopter", B.Sc. thesis, ETH Zurich |
| **Mellinger2011** | D. Mellinger, V. Kumar, "Minimum Snap Trajectory Generation and Control for Quadrotors", ICRA 2011 |
| **CF-firmware** | Bitcraze crazyflie-firmware (`controller_mellinger.c`, `controller_pid.c`, "Controllers in the Crazyflie" docs) |
| **Spec** | PyBullet Simulation Final Project specification (course document) |

Equation numbers like "Lee (15)" refer to the numbered equations in that paper.
In code, every place that implements a paper equation carries a comment `# Lee (n)` / `# Graefe (n)`.

---

## D0. Purpose and scope (context for every decision below)

The simulator exists so **I can understand the controllers myself**. Every choice favours
*traceability to the paper* over realism or speed. Out of scope: PyBullet, collisions, EKF,
sensor noise, aerodynamics (drag, ground effect).

## D1. Pure-numpy implementation (no physics engine)

- **Decision:** write the rigid-body dynamics ourselves in numpy; integrate with fixed-step RK4.
- **Why:** physics hidden inside PyBullet/MuJoCo can't be traced line-by-line to Lee (2)–(5).
  Only dependencies: numpy, scipy, matplotlib (pinned in the repo `requirements.txt`).
- **Alternatives rejected:** gym-pybullet-drones (Panerati 2021; Graefe2026 Fig. 4 also shows its
  CF2.1 model deviates noticeably from real flight); linearised `python-control` models
  (lose the large-angle SO(3) behaviour that is the point of Lee2010).
- **Origin:** design discussion; Lee2010 §II.

## D2. Keep Lee2010's **z-down** convention (decision #1)

- **Decision:** inertial frame `{i1,i2,i3}` with `i3` pointing **down** (gravity = `+g e3`);
  body frame `{b1,b2,b3}` = forward-right-down (FRD), thrust acts along `-b3`.
- **Why:** every line of `dynamics.py` and `controller.py` then matches Lee (2)–(16) symbol for
  symbol, including signs. This is the primary goal (D0).
- **Cost:** Crazyflie firmware, Mellinger2011, Graefe2026 and PyBullet are all **z-up**
  (body forward-left-up, FLU). Conversion is needed at the boundary — see the Migration Guide below.
  Already today one boundary exists: the motor model (D4) is Graefe2026's, which is z-up,
  so `motors.py` converts FRD↔FLU internally.
- **Plots** show *altitude* `h = -z` so "up is up" for the reader.
- **Origin:** Lee2010 §II ("The third body-fixed axis b3 ... points downward").

## D3. Vehicle parameters: Crazyflie 2.1 **Brushless** from Graefe2026 (decision #2)

The design allowed Förster fallbacks; **none were needed** — Graefe2026 Table II and Eqs. (9)–(10)
provide everything. Values (configuration *with propeller guards*, Graefe2026 Table II):

| Symbol | Value | Source |
|---|---|---|
| m | 0.044 kg (0.040 kg without guards) | Graefe Table II |
| J | diag(3.3, 3.6, 5.9)·1e-5 kg m² (diag(1.8, 2.4, 3.0)·1e-5 without guards) | Graefe Table II |
| ℓ (frame width; rotors at (±ℓ/2, ±ℓ/2)) | 0.0707 m | Graefe Table II, Eq. (8) |
| T (motor time constant) | 0.05 s | Graefe Table II |
| K (motor gain, Ω_ss = K·u) | 2900 rad/s | Graefe Table II |
| J_m (rotor inertia) | 0.5e-7 kg m² | Graefe Table II |
| F_thrust(Ω) | −0.23 s³ + 0.562 s² − 0.043 s [N], s = Ω/σ, σ = 2900 | Graefe Eq. (9) |
| τ_f(Ω) | 1e-4·(−3.4 s³ + 8.7 s² + 2.9 s) [N m] | Graefe Eq. (10) |
| g | 9.81 m/s² | Graefe Eq. (1) |

Derived (computed in `params.py`, printed here for reference):
max thrust per rotor 0.289 N (u = 1); total 1.156 N; thrust/weight ≈ 2.68 (Graefe §I says "around 3:1");
hover at Ω ≈ 1594 rad/s (s ≈ 0.55); yaw-torque/thrust ratio at hover κ ≈ 3.39e-3 m.

- **Why guards variant:** it is the one with the larger, more conservative inertia; switch with
  one flag (`params.crazyflie_brushless(guards=False)`). Spec Task Two will replace these with
  our own identified values anyway — `params.py` is the single place to change.
- **Förster2015** is kept as the reference for *method* (Spec Task Two), not for numbers.

## D4. Motor model: Graefe2026 Eqs. (5)–(10), with an "ideal" switch

- **Decision:** two selectable motor models in `motors.py`:
  - `"ideal"` — Lee2010's assumption ("the thrust of each propeller is directly controlled",
    §II): rotor thrusts are applied instantly; only clipped to [0, F_max].
  - `"graefe"` — first-order rotor-speed dynamics Ω̇ = −Ω/T + (K/T)·u (Graefe (5)),
    thrust and drag torque from polynomials (9)–(10), yaw torque includes J_m Ω̇ (Graefe (7)).
    The linear motor ODE is integrated **exactly** over each step (as Graefe §IV-C does).
- **Mixer / allocation:** Lee (1) is a **"+"** layout (rotors on the b1/b2 axes). The Crazyflie is
  an **"×"** layout, so we use Graefe (6)–(8) geometry instead: rotors at
  (x,y) = (+ℓ/2,−ℓ/2), (−ℓ/2,−ℓ/2), (−ℓ/2,+ℓ/2), (+ℓ/2,+ℓ/2) in FLU, yaw signs (−,+,−,+).
  To *allocate* desired (f, M) to rotors we invert this 4×4 matrix using the yaw coefficient κ
  linearised at hover (D3). The *physics* then uses the full nonlinear polynomials — so a small
  yaw-allocation error away from hover is real, visible behaviour, not a bug.
- **Command inversion:** desired rotor thrust → Ω via monotone table interpolation of Eq. (9)
  on s ∈ [0.08, 1] (below s≈0.079 Eq. (9) is negative), → u = Ω/K (steady state), clipped to [0,1].
- **Why:** lets you flip one switch and *see* what 50 ms of motor lag does to Lee's controller,
  which assumes no lag.
- **Origin:** Lee2010 §II, Eq. (1); Graefe2026 Eqs. (5)–(10), Table II.

## D4b. (Added during implementation) "ideal" = Lee literally; "graefe" = moment-priority allocation

- **What happened:** the first flip run fell 176 m without ever rotating. Upside down, Lee (15)
  gives **f < 0** (f = −A·Re3 with Re3 pointing up). Clipping each rotor to [0, F_max] zeroed all
  four rotors, which also zeroed the righting moment.
- **Lee's paper side-steps this:** its Fig. 5(e) shows rotor thrusts going *negative* (to −50 N);
  real fixed-pitch propellers can't.
- **Decision (revises D4):**
  - `"ideal"` = exactly Lee (1): rotor thrusts unlimited and may be negative; yaw = c_τf·f_i
    with c_τf = κ. Reproduces the paper.
  - `"graefe"` = real motors: `allocate_moment_priority()` computes the moment-only rotor split
    first (scaled down only if it alone exceeds F_max), then adds the largest/closest collective
    that fits in [0, F_max]. This is the usual "attitude has priority" rule in flight stacks.
- **What you'll see:** with `graefe`, the Crazyflie still flips upright by t ≈ 1.35 s, but meanwhile
  falls ~19 m (it can't pull "up" while inverted), then the saturated position loop overshoots
  and settles by ~8 s. With `ideal` it loses only ~1 m, as in Lee Fig. 5(c).

## D5. Gains: Lee2010's, rescaled to Crazyflie size (decision #3)

Lee2010 §IV: m = 4.34 kg, J = diag(0.0820, 0.0845, 0.1377), kx = 16m, kv = 5.6m, kR = 8.81, kΩ = 2.54.

- **Rule:** keep the *closed-loop dynamics* (natural frequency, damping), not the raw numbers.
  - Translational: kx, kv are already written ∝ m in Lee → keep `kx = 16 m`, `kv = 5.6 m`
    (ω_n = 4 rad/s, ζ = 0.7 for the position loop).
  - Rotational: near zero error, J ë_R + kΩ ė_R + kR e_R ≈ 0, so ω_n² = kR/J, ζ = kΩ/(2√(kR J)).
    Scale by inertia: `kR = 8.81 · J_cf/J_lee`, `kΩ = 2.54 · J_cf/J_lee`, with
    J_ref = mean(Jxx, Jyy) for each vehicle (roll/pitch dominate). →
    **kR ≈ 3.65e-3, kΩ ≈ 1.05e-3** (ω_n ≈ 10.3 rad/s, ζ ≈ 1.48, same as Lee's vehicle).
- **Kept scalar** (not per-axis matrices) because Lee's stability proofs (Props. 1–3) are stated for
  positive scalar constants.
- **Caveat:** with Graefe's 50 ms motor lag (pole at 20 rad/s) the attitude loop at 10 rad/s still
  has margin but noticeably less; if `"graefe"` runs oscillate, lowering kR first is the fix.
  Final tuned values are recorded at the end of this log.
- **Origin:** Lee2010 §IV; scaling rule is ours.

## D6. Desired angular velocity Ω_d and Ω̇_d by finite differences (decision #4)

- **Decision:** at each controller tick k (dt_c = 2 ms):
  `Ω_d,k = vee(½(M − Mᵀ)) / dt_c`, `M = R_d,k−1ᵀ R_d,k` (first-order log map), and
  `Ω̇_d,k = (Ω_d,k − Ω_d,k−1) / dt_c`. First tick: both zero.
- **Why:** Lee (16) needs Ω_d, Ω̇_d, but Lee2010 does not give closed forms (they depend on
  derivatives of b3d, which contain ė_v ⇒ the vehicle acceleration and trajectory jerk/snap).
  Differencing R_d is short and readable. It differentiates the *actual* R_d, including the
  feedback-driven part, which is what Lee's Ω_d means.
- **Cost:** a 1-tick delay and some numeric noise in Ω̇_d; Ω̇_d is zero for the very first tick.
- **Origin:** our simplification; closed forms in Lee's extended arXiv:1003.2005 / later works.
- Isolated in one function `controller.desired_rates_fd(...)` so it can be swapped (see guide).

## D7. Rates: physics 1 kHz, controller 500 Hz (decision #5)

- Physics RK4 step dt = 1 ms; controller (and motor command) updated every 2 ms, zero-order hold.
- **Why 500 Hz:** CF-firmware runs its attitude controller at 500 Hz (position at 100 Hz). Lee is a
  single loop, so we run all of it at 500 Hz. Physics at 2× the control rate keeps integration
  error well below control effects.
- R is re-orthonormalised by SVD after every RK4 step (RK4 doesn't preserve SO(3) exactly).

## D8. Tests with stdlib `unittest` (decision #6)

- pytest is not a dependency; tests use the standard-library `unittest`
  (`python -m unittest discover -s simple_simulation/tests`).
- Sanity checks: hat/vee round-trip; free fall (f=0) gives z = ½gt²; R stays in SO(3);
  hover equilibrium is held; step-response error converges; flip case Ψ drops below 1;
  z-up adapter round-trip and equivalence.

---

# Future Migration & Integration Guide

## M1. Switching the convention to z-up (ENU / FLU) — exact changes

All z-down–dependent code lines carry the marker **`# [Z-DOWN]`**. Find them with:

```bash
grep -n "\[Z-DOWN\]" simple_simulation/*.py
```

(A current list with line numbers is at the end of this log.)

### The mapping

Let **P = diag(1, −1, −1)** (a rotation by π about x; det P = +1, P = Pᵀ = P⁻¹).
It maps both the world z-down frame → z-up, and the body FRD → FLU:

| Quantity | z-down (Lee) → z-up |
|---|---|
| position, velocity, accel. (world) | x_up = P x_dn, v_up = P v_dn |
| attitude | R_up = P R_dn P |
| body angular velocity, moment | Ω_up = P Ω_dn, M_up = P M_dn |
| inertia | J_up = P J_dn P (= J_dn for a diagonal J) |
| total thrust f, Ψ | unchanged (scalars) |
| e_R, e_Ω | e_up = P e_dn (they're body vectors) |
| heading b1d | b1d_up = P b1d_dn |

### Option A — adapter (recommended first step; zero risk to the physics)

Keep the core in z-down and wrap it. Implemented as `frames.py`:

```python
P = np.diag([1.0, -1.0, -1.0])
def state_to_zup(x, v, R, W):   return P@x, P@v, P@R@P, P@W
def state_from_zup(x, v, R, W): return P@x, P@v, P@R@P, P@W   # P is its own inverse
def vec_to_zup(a):              return P@a      # x_d, v_d, a_d, b1d, M, ...
```

Teammates' z-up code (firmware logs, PyBullet) talks to the adapter; nothing inside changes.
A unit test checks that a z-down simulation mapped through the adapter satisfies the z-up equations.

### Option B — rewrite the core natively in z-up (equation-level changes)

Only gravity/thrust signs change. Rotational equations and SO(3) error definitions are
convention-free.

| Where (`[Z-DOWN]` tag) | Lee z-down | z-up equivalent |
|---|---|---|
| `dynamics.py` translational, Lee (3) | m v̇ = m g e3 − f R e3 | m v̇ = −m g e3 + f R e3 |
| `controller.py` force vector, Lee (12)/(15) | A = −kx e_x − kv e_v − m g e3 + m ẍ_d | A = −kx e_x − kv e_v **+** m g e3 + m ẍ_d |
| `controller.py` b3d, Lee (12) | b3d = −A/‖A‖ | b3d = **+**A/‖A‖ |
| `controller.py` thrust, Lee (15) | f = −A·R e3 | f = **+**A·R e3 |
| Lee (4), (5), (8), (10), (11), (16), R_d construction | — | **unchanged** |
| `motors.py` FRD↔FLU conversion | M_FLU = P M_FRD | remove (body already FLU) |
| `trajectories.py` altitude | z = −h | z = +h |
| `run.py` plots | plot −z as altitude | plot z |
| initial conditions (e.g. flip R(0)) | R0 | P R0 P |

The z-up form of (12)/(15) is exactly the Mellinger2011 / CF-firmware form
(`controller_mellinger.c`: thrust = dot(target_thrust, z_axis)), which makes the later
Lee-vs-Mellinger comparison a direct one.

## M2. Swapping the finite-difference Ω_d / Ω̇_d (D6)

`controller.py` calls exactly one function:

```python
W_d, dW_d = desired_rates_fd(R_d, self._prev_Rd, self._prev_Wd, dt_c)
```

To replace it, implement a function with the same signature/return (body-frame Ω_d, Ω̇_d) and
pass it in via `LeeController(..., desired_rates=my_fn)`. Options:
1. **Analytic** (Lee arXiv:1003.2005 / Mellinger2011 §IV): differentiate b1d, b2d, b3d using
   ẋ_d…x_d⁽⁴⁾ (jerk, snap) and model-predicted acceleration; needs `trajectories.py` to provide
   jerk and snap (currently provides x_d, v_d, a_d; add `j_d`, `s_d`).
2. **Ignore** (Ω_d = Ω̇_d = 0) — what CF-firmware's Mellinger does for the feed-forward when
   no jerk is given; good for hover/step, worse on the figure-8.
Compare with `run.py figure8 --rates fd|zero` (zero variant provided as `desired_rates_zero`).

## M3. Changing gains (D5)

All gains come from `params.lee_gains_scaled(vehicle)`, which applies the D5 scaling rule.
To override: construct `Gains(kx=..., kv=..., kR=..., kW=...)` directly and pass it to
`LeeController`. When parameters change (e.g. our own Task-Two identification), the scaled gains
update automatically because they derive from m and J.

## M4. Plugging into PyBullet later

`LeeController.update(t, state, ref) -> (f, M)` only needs the state (x, v, R, Ω) and a reference.
A PyBullet backend just has to supply the state through the M1 adapter and apply the rotor
forces from `motors.py` (which already outputs per-rotor thrusts in FLU, PyBullet's convention).

---

## Final tuned values & `[Z-DOWN]` line list (2026-11-14)

### Gains: no hand-tuning was needed
The D5 scaled gains passed every scenario in both motor modes unchanged:
`kx = 0.704, kv = 0.2464, kR = 3.651e-3, kΩ = 1.053e-3`.
Check of the scaling rule (test `test_gain_scaling_preserves_dynamics`): Lee's own 4.34 kg
vehicle with Lee's gains and our 44 g Crazyflie with scaled gains reach Ψ < 1 in the flip at
1.328 s vs 1.324 s, so the closed-loop dynamics really are the same.

### Results summary (`python -m simple_simulation.run <scenario> --motors <mode>`)
| scenario | ideal: final ‖e_x‖ | graefe: final ‖e_x‖ | notes |
|---|---|---|---|
| hover | 0 | 0 | |
| step | 0.0000 m | 0.0000 m | |
| figure8 | 0.0003 m | 0.0016 m (max 3 mm after start) | |
| lee_helix | 0.0009 m | ≈0.05 m periodic | 50 ms motor lag shows up as a steady ~5 cm ripple |
| flip | 0 (max fall 1.0 m) | 0 by 8 s (max fall 19.3 m) | see D4b |

### Open discrepancies vs Lee2010 (recorded, not tuned away)
1. **Ψ(0) for case II:** the paper's text says 1.995; its printed R(0) gives 1.9995
   (= 1 − cos 178.2°, consistent with its own "178°"). Treated as a typo in the text.
2. **Flip timing:** Lee reports Ψ < 1 at t = 0.88 s; we get 1.33 s (same with Lee's own vehicle
   parameters, so it is not the scaling). Peak position errors (|y| ≈ 0.6 m, |z| ≈ 1 m) and rotor
   thrust magnitudes match Fig. 5. Likely cause: escape from near 180° takes ~log(1/e_R(0))/λ,
   which is very sensitive to start-up details. Our Ω_d is finite-differenced (zero on tick 1);
   Lee probably used the analytic Ω_d. Checking with the analytic Ω_d (Guide M2, option 1) is the
   natural experiment. With `--rates zero` Ψ < 1 comes at 0.72 s, but position error explodes to 30 m.
3. **Second Ψ spike in graefe flip (t ≈ 3.8 s):** while returning from the 19 m fall, the
   saturated position loop swings b3d quickly; the finite-difference Ω_d spikes (~100 rad/s).
   This is real controller behaviour under saturation, not a numerical fault (all tests stay finite).

### `[Z-DOWN]` lines (from `grep -n "\[Z-DOWN\]" simple_simulation/*.py`)
| file:line | what | z-up change |
|---|---|---|
| `frames.py:13` | P = diag(1,−1,−1) | (the adapter itself) |
| `dynamics.py:30` | Lee (3): `dv = g e3 − (f/m) R e3` | `dv = −g e3 + (f/m) R e3` |
| `controller.py:51` | initial b3d guess = e3 | unchanged (+e3 is "thrust axis" in both) |
| `controller.py:62` | `A = … − m g e3 + m a_d` | `A = … + m g e3 + m a_d` |
| `controller.py:65` | Lee (12): `b3d = −A/‖A‖` | `b3d = +A/‖A‖` |
| `controller.py:87` | Lee (15): `f = −A·R e3` | `f = +A·R e3` |
| `motors.py:80` | M_FLU = P M_FRD | `M_FLU = M` (body already FLU) |
| `motors.py:104` | torques FLU → FRD | return τ_FLU directly |
| `trajectories.py:17` | `alt(h) = −h` | `alt(h) = +h` |
| `trajectories.py:49` | Lee helix in raw z-down coordinates | map with `frames.vec_to_zup` |
| `trajectories.py:58` | Lee R(0) upside down | `P @ R0 @ P` |
| `run.py:25` | plot altitude = −z | plot z |

Line numbers are as of 2026-11-14; the `grep` command is the reliable source.

## D9. Team repository norms (2026-11-28)

- **Rotations:** the team prefers quaternions, and allows DCMs. We use **DCMs (rotation
  matrices)** inside all algorithms. Lee 2010 is written on SO(3) with matrices, and Sec. III-E
  explains why quaternions are avoided for this controller: q and −q are the same attitude
  (double cover), which causes "unwinding". Euler angles are not used anywhere.
- **Angles:** radians in all code; degrees only in printed text and plot labels.
- **Units:** SI throughout; each docstring states units, and gains have units in `params.Gains`.
- **Docstrings:** every function/class documents Inputs (type, units, range), Outputs and
  Assumptions (frames, timing, limits).
