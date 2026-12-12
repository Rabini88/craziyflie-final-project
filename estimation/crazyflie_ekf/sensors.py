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
