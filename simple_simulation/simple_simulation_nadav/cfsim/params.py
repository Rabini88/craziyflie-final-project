"""
All the numbers of the drone in ONE place.

ELI5: this file is the drone's "ID card". How heavy it is, how big it is,
how strong the motors are. Most numbers here are first guesses. In the
System Identification task (Group A) we will measure the real ones and
put them here. Every guess is marked with  # TODO-SYSID.
"""
from dataclasses import dataclass, field
import numpy as np

G = 9.81  # gravity [m/s^2]


@dataclass
class DroneParams:
    # ---- body ----
    mass: float = 0.039            # [kg]  TODO-SYSID (weigh with battery + mocap markers)
    arm_length: float = 0.050      # [m]   center -> motor. TODO-SYSID (measure / CAD)
    Ixx: float = 2.5e-5            # [kg m^2] TODO-SYSID (bifilar pendulum)
    Iyy: float = 2.5e-5            # [kg m^2] TODO-SYSID
    Izz: float = 4.0e-5            # [kg m^2] TODO-SYSID
    drag_coeff: float = 0.01       # [N s/m] simple linear air drag. TODO-SYSID

    # ---- motors ----
    thrust_to_torque: float = 0.006   # k = km/kf [m]. yaw torque = k * thrust. TODO-SYSID
    max_thrust_per_motor: float = 0.25  # [N] TODO-SYSID (thrust stand)
    motor_time_constant: float = 0.05   # [s] first-order lag. ~50 ms measured for the CFB (Grafe et al. 2026). TODO-SYSID

    @property
    def J(self) -> np.ndarray:
        """Inertia matrix (how hard it is to spin the drone)."""
        return np.diag([self.Ixx, self.Iyy, self.Izz])

    @property
    def hover_thrust_per_motor(self) -> float:
        return self.mass * G / 4.0


@dataclass
class MellingerGains:
    """
    Gains in SI units (N, N*m). The firmware uses PWM units, so its
    numbers look different. Rule of thumb used here:
      kp = m * wn^2 ,  kd = 2 * zeta * wn * m      (position)
      kR = J * wn^2 ,  kw = 2 * zeta * wn * J      (attitude)
    """
    kp_xy: float = 0.50
    kd_xy: float = 0.27
    ki_xy: float = 0.06
    kp_z: float = 1.50
    kd_z: float = 0.45
    ki_z: float = 0.08
    i_limit_xy: float = 2.0   # anti-windup [m*s]
    i_limit_z: float = 0.4

    kR_xy: float = 0.0081     # [N m / rad]   (wn ~ 18 rad/s, zeta ~ 0.9)
    kw_xy: float = 0.00081    # [N m s / rad] (wn 25 rang with the 50 ms motor lag)
    kR_z: float = 0.004
    kw_z: float = 0.0008
    gyroscopic_feedforward: bool = True   # firmware does NOT add w x Jw


@dataclass
class SensorParams:
    # IMU (similar order of magnitude to BMI088). TODO: check datasheet
    gyro_noise_std: float = 0.005     # [rad/s]
    acc_noise_std: float = 0.03       # [m/s^2]
    gyro_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))  # [rad/s]
    # Time-of-flight height sensor (Flow deck VL53L1x)
    tof_noise_std: float = 0.005      # [m]
    tof_rate_hz: float = 25.0
    # Motion capture
    mocap_pos_noise_std: float = 0.001   # [m]
    mocap_att_noise_std: float = 0.005   # [rad]
    mocap_rate_hz: float = 100.0


@dataclass
class EKFParams:
    """Values inspired by the Crazyflie firmware defaults (kalman_core.c).
    TODO: verify each one against the firmware source."""
    proc_noise_acc_xy: float = 0.5
    proc_noise_acc_z: float = 1.0
    proc_noise_vel: float = 0.0
    proc_noise_pos: float = 0.0
    proc_noise_att: float = 0.0
    meas_noise_gyro_rp: float = 0.1
    meas_noise_gyro_yaw: float = 0.1
    init_std_pos_xy: float = 1.0      # firmware uses 100, smaller here so plots look nice
    init_std_pos_z: float = 1.0
    init_std_vel: float = 0.01
    init_std_att_rp: float = 0.01
    init_std_att_yaw: float = 0.01
    # measurement std used INSIDE the filter (can differ from the true sensor noise!)
    ext_pos_std: float = 0.01
    ext_quat_std: float = 0.0045
    tof_std: float = 0.01
    predict_rate_hz: float = 100.0


@dataclass
class SimConfig:
    duration: float = 20.0          # [s]
    control_rate_hz: float = 500.0  # Mellinger runs at 500 Hz in the firmware
    trajectory: str = "figure8"     # hover | step | circle | figure8
    use_ekf_in_loop: bool = True    # False = controller sees the TRUE state
    mocap_mode: str = "pose"        # none | pos | pose
    use_tof: bool = True
    seed: int = 0
    rtol: float = 1e-6
    atol: float = 1e-9
