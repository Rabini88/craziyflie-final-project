"""
Mixer: turns (total thrust, 3 torques) into 4 motor thrusts, and back.

Motor layout ("X" frame, seen from above, x = nose, y = left):

        M4 (front-left)    M1 (front-right)
                  \\        /
                   [ body ]
                  /        \\
        M3 (back-left)     M2 (back-right)

Same formulas as power_distribution_quadrotor.c in the firmware
(force mode). TODO: double check spin directions against Bitcraze docs.
"""
import numpy as np


def allocation_matrix(arm_length, thrust_to_torque):
    """[T, tx, ty, tz]^T = A @ [f1, f2, f3, f4]^T"""
    a = arm_length * 0.70710678  # motor offset along x and along y
    k = thrust_to_torque
    return np.array([
        [1.0, 1.0, 1.0, 1.0],
        [-a, -a, a, a],     # roll  torque = sum( y_i * f_i )
        [-a, a, a, -a],     # pitch torque = sum(-x_i * f_i )
        [-k, k, -k, k],     # yaw   torque from propeller drag
    ])


class Mixer:
    def __init__(self, params):
        self.p = params
        self.A = allocation_matrix(params.arm_length, params.thrust_to_torque)
        self.A_inv = np.linalg.inv(self.A)

    def forces_to_wrench(self, f):
        return self.A @ f

    def wrench_to_forces(self, thrust, torque):
        """Ask for thrust and torques, get motor thrusts (clipped to what the motors can do)."""
        f = self.A_inv @ np.concatenate([[thrust], torque])
        return np.clip(f, 0.0, self.p.max_thrust_per_motor)
