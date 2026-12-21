"""
Nonlinear equations of motion (Newton-Euler) written as an ODE:  x_dot = f(t, x, u)

ELI5: this is "the physics". Given where the drone is now and what the motors
are told to do, it says how everything changes in the next tiny moment.
scipy's solve_ivp (RK45) then adds up all these tiny moments.

State x (17 numbers):
    x[0:3]   p      position in world        [m]
    x[3:6]   v      velocity in world        [m/s]
    x[6:10]  q      attitude quaternion [w,x,y,z] (body -> world)
    x[10:13] omega  angular velocity in body [rad/s]
    x[13:17] f      actual thrust of each motor [N]
Input u (4 numbers): commanded thrust of each motor [N]
"""
import numpy as np
from .params import G
from .rotations import quat_to_rot, quat_mul
from .mixer import allocation_matrix

IDX_P = slice(0, 3)
IDX_V = slice(3, 6)
IDX_Q = slice(6, 10)
IDX_W = slice(10, 13)
IDX_F = slice(13, 17)
STATE_SIZE = 17
E3 = np.array([0.0, 0.0, 1.0])


class QuadrotorDynamics:
    def __init__(self, params):
        self.p = params
        self.J = params.J
        self.J_inv = np.linalg.inv(self.J)
        self.A = allocation_matrix(params.arm_length, params.thrust_to_torque)

    def initial_state(self, position=(0.0, 0.0, 0.0), yaw=0.0):
        x = np.zeros(STATE_SIZE)
        x[IDX_P] = position
        x[IDX_Q] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
        return x

    def derivative(self, t, x, f_cmd):
        p = x[IDX_P]
        v = x[IDX_V]
        q = x[IDX_Q]
        w = x[IDX_W]
        f = x[IDX_F]

        R = quat_to_rot(q)
        wrench = self.A @ f            # [T, tau_x, tau_y, tau_z]
        T, tau = wrench[0], wrench[1:]

        # --- Newton: m * v_dot = R e3 T - m g e3 - Kd v ---
        acc = (R @ E3) * T / self.p.mass - G * E3 - self.p.drag_coeff * v / self.p.mass

        # --- very simple floor: the drone cannot go through the ground ---
        p_dot = v.copy()
        if p[2] <= 0.0 and v[2] <= 0.0 and acc[2] <= 0.0:
            acc = np.zeros(3)          # resting on the floor (no sliding, no falling)
            p_dot = np.zeros(3)

        # --- quaternion kinematics: q_dot = 0.5 q (x) [0, w] ---
        q_dot = 0.5 * quat_mul(q, np.concatenate([[0.0], w]))

        # --- Euler: J w_dot = tau - w x (J w) ---
        w_dot = self.J_inv @ (tau - np.cross(w, self.J @ w))

        # --- motors: first-order lag toward the command ---
        f_dot = (f_cmd - f) / self.p.motor_time_constant

        return np.concatenate([p_dot, acc, q_dot, w_dot, f_dot])

    def specific_force_body(self, x):
        """What an ideal accelerometer feels [m/s^2] in body frame (gravity NOT included).
        a_meas = R^T (v_dot + g e3)"""
        R = quat_to_rot(x[IDX_Q])
        T = np.sum(x[IDX_F])
        on_ground = x[2] <= 1e-6 and T < self.p.mass * G
        if on_ground:
            return R.T @ (G * E3)   # floor pushes up with exactly m*g
        drag = -self.p.drag_coeff * x[IDX_V] / self.p.mass
        return E3 * T / self.p.mass + R.T @ drag
