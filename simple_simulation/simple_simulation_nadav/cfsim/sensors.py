"""
Fake sensors: they look at the TRUE state and give back a noisy reading,
like real sensors do.

ELI5: the simulation knows the truth. The drone does not. These functions
are the "foggy glasses" between the truth and the drone's brain.
"""
import numpy as np
from .dynamics import IDX_P, IDX_Q, IDX_W
from .rotations import quat_to_rot, quat_mul, rotvec_to_quat, quat_normalize


class Sensors:
    def __init__(self, sensor_params, dynamics, rng):
        self.s = sensor_params
        self.dyn = dynamics
        self.rng = rng

    def imu(self, x):
        """Gyro [rad/s] and accelerometer [m/s^2], both in body frame."""
        gyro = x[IDX_W] + self.s.gyro_bias + self.rng.normal(0, self.s.gyro_noise_std, 3)
        acc = self.dyn.specific_force_body(x) + self.rng.normal(0, self.s.acc_noise_std, 3)
        return gyro, acc

    def tof(self, x):
        """Distance to the floor measured along the body z axis [m]. None if too tilted."""
        R = quat_to_rot(x[IDX_Q])
        if R[2, 2] < 0.5:      # more than ~60 deg tilt: the laser misses the floor
            return None
        return x[2] / R[2, 2] + self.rng.normal(0, self.s.tof_noise_std)

    def mocap(self, x):
        """Position [m] and quaternion from the motion-capture cameras."""
        pos = x[IDX_P] + self.rng.normal(0, self.s.mocap_pos_noise_std, 3)
        dq = rotvec_to_quat(self.rng.normal(0, self.s.mocap_att_noise_std, 3))
        q = quat_normalize(quat_mul(x[IDX_Q], dq))
        return pos, q
