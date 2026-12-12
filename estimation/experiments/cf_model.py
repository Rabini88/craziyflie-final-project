"""
Crazyflie-scale plant, motor model, mixer and sensor models.

Same physics as quadsim/basic_sim.py (Lee 2010 rigid body, z up, body x = nose,
y = left, z = up, R maps body -> world, Omega in body frame), but with:
  - Crazyflie 2.1 Brushless numbers from the firmware (platform_defaults_cf21bl.h)
  - the firmware's X-frame motor layout and force/torque mixer
  - first-order motor lag (commanded thrust != actual thrust)
  - a ground contact so the drone can sit, take off, and land
  - IMU and motion-capture models that output exactly what the firmware gets

Numbers marked PLACEHOLDER are waiting for Group A's system identification.
"""
from dataclasses import dataclass, field
import numpy as np

G = 9.81
E3 = np.array([0.0, 0.0, 1.0])


# ---------------------------------------------------------------------------
# Parameters
# ---------------------------------------------------------------------------
@dataclass
class CFParams:
    mass: float = 0.0393                   # kg, firmware CF_MASS for cf21bl (guards + LH deck)
    J: np.ndarray = field(default_factory=lambda: np.diag([16.57e-6, 16.66e-6, 29.26e-6]))
    #               ^ PLACEHOLDER: Foerster's brushed CF2.0 inertia, also what controller_lee.c uses
    arm: float = 0.050                     # m, firmware ARM_LENGTH (centre to motor)
    thrust2torque: float = 0.00569         # m, firmware THRUST2TORQUE (cf21bl)
    thrust_max: float = 0.20               # N per motor, firmware THRUST_MAX (cf21bl)
    motor_tau: float = 0.02                # s, PLACEHOLDER motor time constant
    drag: np.ndarray = field(default_factory=lambda: np.zeros(3))  # body-frame linear drag [1/s], off by default

    @property
    def J_inv(self):
        return np.linalg.inv(self.J)


# ---------------------------------------------------------------------------
# Mixer: copy of power_distribution_quadrotor.c, powerDistributionForceTorque()
# Motors: M1 front-right, M2 back-right, M3 back-left, M4 front-left.
# ---------------------------------------------------------------------------
def mixer(thrust, torque, P: CFParams):
    """(total thrust [N], body torque [Nm]) -> 4 motor thrusts [N], clipped like the firmware."""
    arm = 0.707106781 * P.arm
    r = 0.25 / arm * torque[0]
    p = 0.25 / arm * torque[1]
    t = 0.25 * thrust
    y = 0.25 * torque[2] / P.thrust2torque
    f = np.array([t - r - p - y,
                  t - r + p + y,
                  t + r + p - y,
                  t + r - p + y])
    return np.clip(f, 0.0, P.thrust_max)


def motor_wrench(f, P: CFParams):
    """4 motor thrusts -> (total thrust, body torque). Inverse of the mixer geometry."""
    arm = 0.707106781 * P.arm
    thrust = f.sum()
    tx = arm * (-f[0] - f[1] + f[2] + f[3])
    ty = arm * (-f[0] + f[1] + f[2] - f[3])
    tz = P.thrust2torque * (-f[0] + f[1] - f[2] + f[3])
    return thrust, np.array([tx, ty, tz])


# ---------------------------------------------------------------------------
# Plant. State x = (p, v, R, Omega, f_motor) = 3+3+9+3+4 = 22 numbers.
# ---------------------------------------------------------------------------
def hat(w):
    return np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])


def pack(p, v, R, W, f):
    return np.concatenate((p, v, R.reshape(9), W, f))


def unpack(x):
    return x[0:3], x[3:6], x[6:15].reshape(3, 3), x[15:18], x[18:22]


def plant(x, f_cmd, P: CFParams):
    p, v, R, W, f = unpack(x)
    thrust, M = motor_wrench(f, P)
    v_body = R.T @ v
    p_dot = v
    v_dot = -G * E3 + (thrust / P.mass) * (R @ E3) - R @ (P.drag * v_body)
    R_dot = R @ hat(W)
    W_dot = P.J_inv @ (M - np.cross(W, P.J @ W))
    f_dot = (f_cmd - f) / P.motor_tau
    return pack(p_dot, v_dot, R_dot, W_dot, f_dot)


def rk4_step(x, u, dt, P):
    k1 = plant(x, u, P)
    k2 = plant(x + dt / 2 * k1, u, P)
    k3 = plant(x + dt / 2 * k2, u, P)
    k4 = plant(x + dt * k3, u, P)
    x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    p, v, R, W, f = unpack(x)
    U, _, Vt = np.linalg.svd(R)
    return pack(p, v, U @ Vt, W, f)


class Quad:
    """Truth simulator with a flat floor at z = 0."""

    def __init__(self, P: CFParams, p0=np.zeros(3), yaw0=0.0):
        self.P = P
        c, s = np.cos(yaw0), np.sin(yaw0)
        R0 = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        self.x = pack(np.array(p0, float), np.zeros(3), R0, np.zeros(3), np.zeros(4))
        self.on_ground = p0[2] <= 0.0
        self.accel_world = np.zeros(3)     # true acceleration, for the IMU

    def step(self, f_cmd, dt):
        x_new = rk4_step(self.x, f_cmd, dt, self.P)
        p, v, R, W, f = unpack(x_new)
        thrust, _ = motor_wrench(f, self.P)
        if p[2] <= 0.0 and (thrust < self.P.mass * G):
            # resting on the floor: kill vertical motion, level out, no spin
            yaw = np.arctan2(R[1, 0], R[0, 0])
            c, s = np.cos(yaw), np.sin(yaw)
            R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
            x_new = pack(np.array([p[0], p[1], 0.0]), np.zeros(3), R, np.zeros(3), f)
            self.accel_world = np.zeros(3)
            self.on_ground = True
        else:
            self.accel_world = (v - self.x[3:6]) / dt
            self.on_ground = False
        self.x = x_new

    # convenience accessors
    @property
    def p(self): return self.x[0:3]
    @property
    def v(self): return self.x[3:6]
    @property
    def R(self): return self.x[6:15].reshape(3, 3)
    @property
    def W(self): return self.x[15:18]
    @property
    def f(self): return self.x[18:22]


# ---------------------------------------------------------------------------
# Sensors
# ---------------------------------------------------------------------------
class LPF2p:
    """Port of the firmware's 2-pole Butterworth low-pass (utils/src/filter.c)."""

    def __init__(self, fs, fc, n=3):
        fr = fs / fc
        ohm = np.tan(np.pi / fr)
        c = 1.0 + 2.0 * np.cos(np.pi / 4.0) * ohm + ohm * ohm
        self.b0 = ohm * ohm / c
        self.b1 = 2.0 * self.b0
        self.b2 = self.b0
        self.a1 = 2.0 * (ohm * ohm - 1.0) / c
        self.a2 = (1.0 - 2.0 * np.cos(np.pi / 4.0) * ohm + ohm * ohm) / c
        self.d1 = np.zeros(n)
        self.d2 = np.zeros(n)

    def __call__(self, x):
        d0 = x - self.d1 * self.a1 - self.d2 * self.a2
        y = d0 * self.b0 + self.d1 * self.b1 + self.d2 * self.b2
        self.d2, self.d1 = self.d1, d0
        return y


@dataclass
class IMUNoise:
    gyro_std_dps: float = 0.5        # per-sample white noise (BMI088 density ~0.3 dps at 1 kHz, plus some vibration)
    acc_std_g: float = 0.02          # per-sample white noise; in flight this is dominated by prop vibration
    gyro_bias_dps: tuple = (0.0, 0.0, 0.0)   # residual bias after the driver's at-rest calibration
    acc_bias_g: tuple = (0.0, 0.0, 0.0)


class IMU:
    """BMI088-like IMU at 1 kHz. Outputs what the sensor task hands the estimator:
    acc in g (specific force, body frame), gyro in deg/s, both after the firmware's
    LPF (gyro 80 Hz, acc 30 Hz, sensors_bmi088_bmp3xx.c)."""

    def __init__(self, noise: IMUNoise, rng, fs=1000.0):
        self.n = noise
        self.rng = rng
        self.gyro_lpf = LPF2p(fs, 80.0)
        self.acc_lpf = LPF2p(fs, 30.0)

    def read(self, quad: Quad):
        R = quad.R
        spec_force = R.T @ (quad.accel_world + G * E3)          # what an accelerometer feels
        acc_g = spec_force / G + self.n.acc_bias_g + self.rng.normal(0, self.n.acc_std_g, 3)
        gyro = np.degrees(quad.W) + self.n.gyro_bias_dps + self.rng.normal(0, self.n.gyro_std_dps, 3)
        return self.acc_lpf(acc_g), self.gyro_lpf(gyro)


@dataclass
class MocapNoise:
    rate_hz: float = 100.0
    pos_std_m: float = 0.001         # ~1 mm, typical for Vicon/OptiTrack on a small marker set
    att_std_rad: float = 0.003       # ~0.2 deg rotation noise
    latency_ms: int = 0              # delay before the measurement reaches the EKF


def rot_to_quat_xyzw(R):
    """Rotation matrix -> quaternion (x, y, z, w), w >= 0."""
    tr = np.trace(R)
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    return q if w >= 0 else -q


def quat_xyzw_to_rot(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def expm_so3(phi):
    th = np.linalg.norm(phi)
    if th < 1e-12:
        return np.eye(3) + hat(phi)
    K = hat(phi / th)
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


class Mocap:
    """Motion capture: noisy position and attitude at a fixed rate, with optional latency."""

    def __init__(self, noise: MocapNoise, rng):
        self.n = noise
        self.rng = rng
        self.period_ms = int(round(1000.0 / noise.rate_hz))
        self.queue = []                      # (deliver_at_ms, pos, quat_xyzw)

    def poll(self, now_ms, quad: Quad):
        """Call every 1 ms. Returns the list of (pos, quat) samples that arrive now."""
        if now_ms % self.period_ms == 0:
            pos = quad.p + self.rng.normal(0, self.n.pos_std_m, 3)
            R_meas = quad.R @ expm_so3(self.rng.normal(0, self.n.att_std_rad, 3))
            self.queue.append((now_ms + self.n.latency_ms, pos, rot_to_quat_xyzw(R_meas)))
        out = [(p, q) for t, p, q in self.queue if t <= now_ms]
        self.queue = [e for e in self.queue if e[0] > now_ms]
        return out
