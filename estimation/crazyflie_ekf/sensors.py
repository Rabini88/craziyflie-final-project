"""
Sensor models that turn a simulator's TRUE state into what the drone's estimator receives.

Any simulator (numpy, PyBullet, ...) can use these: they only need the true state
(position, velocity, attitude, body rate) and, if available, the true acceleration.
All inputs and outputs are SI, world z-up, body forward-left-up.
"""
from dataclasses import dataclass

import numpy as np

from .rotations import rot_to_quat_xyzw, expm_so3

G = 9.81
E3 = np.array([0.0, 0.0, 1.0])


class LPF2p:
    """Port of the firmware's 2-pole Butterworth low-pass filter (utils/src/filter.c)."""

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
class ImuNoise:
    """IMU noise (per 1 kHz sample, before the low-pass filter).

    Fields:
        gyro_std  : float [rad/s], white noise std (default ~0.5 deg/s: BMI088 plus some vibration).
        acc_std   : float [m/s^2], white noise std (default ~0.02 g; prop vibration dominates in flight).
        gyro_bias : (3,) [rad/s], constant bias left after the driver's at-rest calibration.
        acc_bias  : (3,) [m/s^2], constant accelerometer bias.
    """
    gyro_std: float = np.radians(0.5)
    acc_std: float = 0.02 * G
    gyro_bias: tuple = (0.0, 0.0, 0.0)
    acc_bias: tuple = (0.0, 0.0, 0.0)


class ImuModel:
    """BMI088-like IMU at 1 kHz with the firmware's low-pass filters (gyro 80 Hz, acc 30 Hz).

    read() Inputs:
        R           : (3, 3) true attitude, body -> world.
        Omega       : (3,) [rad/s] true body rate.
        accel_world : (3,) [m/s^2] true acceleration of the CoM, world frame (gravity NOT included).
    read() Outputs:
        acc  : (3,) [m/s^2] specific force in body frame (reads +9.81 on z when level at rest).
        gyro : (3,) [rad/s] body rate.
    """

    def __init__(self, noise=None, rng=None, fs=1000.0):
        self.n = noise or ImuNoise()
        self.rng = rng if rng is not None else np.random.default_rng(0)
        self.gyro_lpf = LPF2p(fs, 80.0)
        self.acc_lpf = LPF2p(fs, 30.0)

    def read(self, R, Omega, accel_world):
        spec_force = np.asarray(R).T @ (np.asarray(accel_world) + G * E3)
        acc = spec_force + self.n.acc_bias + self.rng.normal(0.0, self.n.acc_std, 3)
        gyro = np.asarray(Omega) + self.n.gyro_bias + self.rng.normal(0.0, self.n.gyro_std, 3)
        return self.acc_lpf(acc), self.gyro_lpf(gyro)


@dataclass
class MocapNoise:
    """Motion capture model settings.

    Fields:
        rate_hz    : float [Hz], sample rate (100 Hz is what we stream to the drone).
        pos_std    : float [m], position noise std (~1 mm for Vicon/OptiTrack).
        att_std    : float [rad], attitude noise std per axis (~0.2 deg).
        latency_ms : int [ms], delay from capture to the estimator.
    """
    rate_hz: float = 100.0
    pos_std: float = 0.001
    att_std: float = 0.003
    latency_ms: int = 0


class MocapModel:
    """Noisy position + attitude at a fixed rate, with optional latency and dropouts.

    poll() Inputs:
        now_ms : int [ms], current time; call once per millisecond.
        x      : (3,) [m] true position, world.
        R      : (3, 3) true attitude, body -> world.
    poll() Outputs:
        list of (pos (3,) [m], quat_xyzw (4,)) samples that arrive at this millisecond (usually 0 or 1).
    """

    def __init__(self, noise=None, rng=None):
        self.n = noise or MocapNoise()
        self.rng = rng if rng is not None else np.random.default_rng(1)
        self.period_ms = int(round(1000.0 / self.n.rate_hz))
        self.queue = []
        self.dropout = None          # (t0_s, t1_s): no samples arrive in this window

    def poll(self, now_ms, x, R):
        if now_ms % self.period_ms == 0:
            pos = np.asarray(x) + self.rng.normal(0.0, self.n.pos_std, 3)
            R_meas = np.asarray(R) @ expm_so3(self.rng.normal(0.0, self.n.att_std, 3))
            self.queue.append((now_ms + self.n.latency_ms, pos, rot_to_quat_xyzw(R_meas)))
        out = [(p, q) for t, p, q in self.queue if t <= now_ms]
        self.queue = [e for e in self.queue if e[0] > now_ms]
        if self.dropout and self.dropout[0] <= now_ms / 1000.0 < self.dropout[1]:
            return []
        return out


# ---------------- Flow deck v2 (optional) ----------------
# Firmware constants (mm_flow.c, flowdeck_v1v2.c): the filter predicts the pixel count from
# body velocity / height with these numbers, so FlowNoise.scale = 1.0 means the real sensor
# matches the firmware's camera model exactly.
FLOW_NPIX = 35.0                 # [pixels] across the field of view
FLOW_THETAPIX = 0.71674          # [rad] 2*sin(42 deg / 2), 42 deg aperture
FLOW_RESOLUTION = 0.10           # the chip reports 10x the motion pixels
FLOW_OUTLIER_LIMIT = 100         # [pixels] driver drops a reading at or above this
TOF_HALF_CONE = np.radians(15.0 / 2.0)   # mm_tof.c: closest point in a 15 deg cone
TOF_MAX_RANGE = 5.0              # [m] zranger2.c drops readings at or above this


@dataclass
class FlowNoise:
    """Flow deck optical flow (PMW3901) model settings.

    Fields:
        rate_hz  : float [Hz], readings per second (driver reads every 10 ms: 100 Hz).
        flow_std : float [pixels], noise std per reading, same for x and y (raw counts).
        scale    : float, true pixels per firmware-predicted pixel (1.0 = firmware camera model).
        deck_pos : (3,) [m], flow sensor position from the centre of mass, body FLU.
    """
    rate_hz: float = 100.0
    flow_std: float = 2.0
    scale: float = 1.0
    deck_pos: tuple = (0.0, 0.0, 0.0)


class FlowModel:
    """Optical flow readings from the true motion, as the Flow deck driver sends them.

    poll() Inputs:
        now_ms : int [ms], current time; call once per millisecond.
        x      : (3,) [m] true position, world (floor at z = 0).
        v      : (3,) [m/s] true velocity, world.
        R      : (3, 3) true attitude, body -> world.
        Omega  : (3,) [rad/s] true body rate.
    poll() Outputs:
        list of (dpixelx, dpixely, dt [s]) readings that arrive at this millisecond (0 or 1).
    """

    def __init__(self, noise=None, rng=None):
        self.n = noise or FlowNoise()
        self.rng = rng if rng is not None else np.random.default_rng(2)
        self.period_ms = int(round(1000.0 / self.n.rate_hz))
        self.dropout = None          # (t0_s, t1_s): no readings arrive in this window

    def poll(self, now_ms, x, v, R, Omega):
        if now_ms % self.period_ms != 0:
            return []
        if self.dropout and self.dropout[0] <= now_ms / 1000.0 < self.dropout[1]:
            return []
        R = np.asarray(R)
        dt = self.period_ms / 1000.0
        v_cam = R.T @ np.asarray(v) + np.cross(Omega, self.n.deck_pos)   # body frame
        z = max(float(x[2]), 0.1)                                        # firmware saturation
        k = self.n.scale * dt * FLOW_NPIX / FLOW_THETAPIX / FLOW_RESOLUTION
        px = k * (v_cam[0] * R[2, 2] / z - Omega[1])
        py = k * (v_cam[1] * R[2, 2] / z + Omega[0])
        px, py = np.round(np.array([px, py]) + self.rng.normal(0.0, self.n.flow_std, 2))
        if abs(px) >= FLOW_OUTLIER_LIMIT or abs(py) >= FLOW_OUTLIER_LIMIT:
            return []
        return [(float(px), float(py), dt)]


@dataclass
class TofNoise:
    """Flow deck height sensor (VL53L1x) model settings.

    Fields:
        rate_hz   : float [Hz], readings per second (driver reads every 25 ms: 40 Hz).
        std_scale : float, noise std as a multiple of the driver's own model (firmware.tof_std_dev:
                    2.5 mm at 2.5 m, 0.2 m at 4 m). 1.0 = the real sensor matches that model.
        bias      : float [m], constant offset on every reading.
    """
    rate_hz: float = 40.0
    std_scale: float = 1.0
    bias: float = 0.0


class TofModel:
    """Height readings along the body z axis, as the Flow deck v2 driver sends them.

    poll() Inputs:
        now_ms : int [ms], current time; call once per millisecond.
        x      : (3,) [m] true position, world (floor at z = 0).
        R      : (3, 3) true attitude, body -> world.
    poll() Outputs:
        list of distances [m] that arrive at this millisecond (0 or 1).
    """

    def __init__(self, noise=None, rng=None):
        from .firmware import tof_std_dev
        self._std = tof_std_dev
        self.n = noise or TofNoise()
        self.rng = rng if rng is not None else np.random.default_rng(3)
        self.period_ms = int(round(1000.0 / self.n.rate_hz))
        self.dropout = None          # (t0_s, t1_s): no readings arrive in this window

    def poll(self, now_ms, x, R):
        if now_ms % self.period_ms != 0:
            return []
        if self.dropout and self.dropout[0] <= now_ms / 1000.0 < self.dropout[1]:
            return []
        tilt = np.arccos(np.clip(np.asarray(R)[2, 2], -1.0, 1.0))
        if tilt >= np.pi / 2:
            return []
        d = max(float(x[2]), 0.0) / np.cos(max(tilt - TOF_HALF_CONE, 0.0))
        d += self.n.bias + self.rng.normal(0.0, self.n.std_scale * self._std(d))
        d = round(d, 3)                               # the driver works in whole mm
        if d >= TOF_MAX_RANGE or d < 0.0:
            return []
        return [d]
