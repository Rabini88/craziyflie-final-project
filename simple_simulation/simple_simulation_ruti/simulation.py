import os
os.environ['DISPLAY'] = ':0'

import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D


class QuadrotorSim:
    def __init__(self):
        # Crazyflie 2.1 physical parameters (stock configuration)
        self.m = 0.027  # Total mass (kg)
        self.J = np.diag([1.395e-5, 1.395e-5, 2.173e-5])  # Inertia matrix (kg*m^2)
        self.J_inv = np.linalg.inv(self.J)
        self.g = 9.81
        self.e3 = np.array([0.0, 0.0, 1.0])

        # State initialization
        self.x = np.array([0.0, 0.0, 0.0])       # Position in inertial frame (m)
        self.v = np.array([0.0, 0.0, 0.0])       # Velocity in inertial frame (m/s)
        self.R = np.eye(3)                       # Rotation matrix (body to inertial)
        self.Omega = np.array([0.0, 0.0, 0.0])   # Angular velocity in body frame (rad/s)

    def hat_map(self, v):
        """Converts a 3D vector to a skew-symmetric matrix."""
        return np.array([
            [0.0, -v[2], v[1]],
            [v[2], 0.0, -v[0]],
            [-v[1], v[0], 0.0]
        ])

    def step(self, f, M, dt):
        """Advances the quadrotor dynamics by one time step using Euler integration."""
        x_dot = self.v
        v_dot = self.g * self.e3 - (f / self.m) * (self.R @ self.e3)
        R_dot = self.R @ self.hat_map(self.Omega)
        Omega_dot = self.J_inv @ (M - np.cross(self.Omega, self.J @ self.Omega))

        self.x = self.x + x_dot * dt
        self.v = self.v + v_dot * dt
        self.R = self.R + R_dot * dt
        self.Omega = self.Omega + Omega_dot * dt

        # Re-orthogonalize rotation matrix to stay on SO(3)
        U, _, Vt = np.linalg.svd(self.R)
        self.R = U @ Vt


class GeometricController:
    def __init__(self):
        # Crazyflie 2.1 physical parameters
        self.m = 0.027
        self.J = np.diag([1.395e-5, 1.395e-5, 2.173e-5])
        self.g = 9.81
        self.e3 = np.array([0.0, 0.0, 1.0])

        # Scaled controller gains for Crazyflie 2.1
        self.kx = 16.0 * self.m
        self.kv = 5.6 * self.m
        self.kR = 0.0025
        self.kOmega = 0.0005

    def vee_map(self, R_skew):
        """Converts a skew-symmetric matrix back to a 3D vector."""
        return np.array([R_skew[2, 1], R_skew[0, 2], R_skew[1, 0]])

    def get_control(self, x, v, R, Omega, xd, vd, ad, b1d):
        """Computes total thrust (f) and body moment (M) using Lee's geometric controller."""
        e_x = x - xd
        e_v = v - vd

        # Desired force vector with acceleration feed-forward
        A = -self.kx * e_x - self.kv * e_v - self.m * self.g * self.e3 + self.m * ad

        b3d = -A / np.linalg.norm(A)
        b2d = np.cross(b3d, b1d)
        b2d = b2d / np.linalg.norm(b2d)
        b1d_actual = np.cross(b2d, b3d)

        Rd = np.column_stack((b1d_actual, b2d, b3d))

        f = -np.dot(A, R @ self.e3)
        e_R = 0.5 * self.vee_map(Rd.T @ R - R.T @ Rd)
        e_Omega = Omega

        M = -self.kR * e_R - self.kOmega * e_Omega + np.cross(Omega, self.J @ Omega)

        return f, M


def generate_smooth_trajectory(t, total_time, start_pos, end_pos):
    """Generates a 5th-order (minimum-jerk) polynomial trajectory."""
    if t >= total_time:
        return end_pos, np.zeros(3), np.zeros(3)

    tau = t / total_time

    c_p = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    c_v = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / total_time
    c_a = (60 * tau - 180 * tau**2 + 120 * tau**3) / (total_time**2)

    distance = end_pos - start_pos

    x_d = start_pos + distance * c_p
    v_d = distance * c_v
    a_d = distance * c_a

    return x_d, v_d, a_d


# Simulation Setup
sim = QuadrotorSim()
controller = GeometricController()

start_position = np.array([0.0, 0.0, 0.0])
target_position = np.array([1.0, -0.5, -1.5])  # Typical indoor target for Crazyflie (Z down)
target_heading = np.array([1.0, 0.0, 0.0])

dt = 0.002  # 500 Hz simulation step
flight_time = 4.0
simulation_time = 6.0
time_steps = int(simulation_time / dt)

history_x = np.zeros((time_steps, 3))
history_xd = np.zeros((time_steps, 3))
history_t = np.linspace(0, simulation_time, time_steps)

for i in range(time_steps):
    t = i * dt

    x_d, v_d, a_d = generate_smooth_trajectory(t, flight_time, start_position, target_position)
    f, M = controller.get_control(sim.x, sim.v, sim.R, sim.Omega, x_d, v_d, a_d, target_heading)
    sim.step(f, M, dt)

    history_x[i, :] = sim.x
    history_xd[i, :] = x_d

# Plotting the Results
fig = plt.figure(figsize=(14, 6))

# Plot 1: 3D Trajectory
ax1 = fig.add_subplot(121, projection='3d')
ax1.plot(history_x[:, 0], history_x[:, 1], history_x[:, 2], label='Actual Quadrotor Path', color='b', linewidth=2)
ax1.plot(history_xd[:, 0], history_xd[:, 1], history_xd[:, 2], label='Planned Reference Path', color='orange', linestyle='--', linewidth=2)
ax1.scatter(start_position[0], start_position[1], start_position[2], color='g', marker='o', s=100, label='Start')
ax1.scatter(target_position[0], target_position[1], target_position[2], color='r', marker='x', s=100, label='Target')
ax1.set_xlabel('X Position (m)')
ax1.set_ylabel('Y Position (m)')
ax1.set_zlabel('Z Position (m)')
ax1.set_title('Crazyflie 2.1 - 3D Flight Trajectory')
ax1.invert_zaxis()
ax1.legend()

# Plot 2: Position vs Time
ax2 = fig.add_subplot(122)
ax2.plot(history_t, history_x[:, 0], label='Actual X', color='r')
ax2.plot(history_t, history_xd[:, 0], label='Planned X', color='r', linestyle='--', alpha=0.5)
ax2.plot(history_t, history_x[:, 1], label='Actual Y', color='g')
ax2.plot(history_t, history_xd[:, 1], label='Planned Y', color='g', linestyle='--', alpha=0.5)
ax2.plot(history_t, history_x[:, 2], label='Actual Z', color='b')
ax2.plot(history_t, history_xd[:, 2], label='Planned Z', color='b', linestyle='--', alpha=0.5)
ax2.set_xlabel('Time (s)')
ax2.set_ylabel('Position (m)')
ax2.set_title('Crazyflie 2.1 - Position Tracking Over Time')
ax2.legend()
ax2.grid(True)

plt.tight_layout()
plt.show()