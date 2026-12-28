"""
CrazyflieEKF: the firmware EKF behind an SI-unit, sim-agnostic interface.

This is the module other code should call. It follows estimation/INTERFACE.md:
inputs and outputs in SI units, world frame z-up, body frame forward-left-up (FLU),
attitude as a quaternion (x, y, z, w) and a rotation matrix, both body -> world.
"""
from dataclasses import dataclass, field

import numpy as np

from .firmware import FirmwareEKF, GRAVITY, EXT_POS_STD_DEV, EXT_QUAT_STD_DEV, FLOW_STD_FIXED
from .rotations import quat_xyzw_to_rot

MOCAP_MODES = ("extpose", "extpos", "none")


@dataclass
class EstimatorOutput:
    """One state estimate (see estimation/INTERFACE.md, section 3).

    Fields:
        t       : float [s], time of this estimate.
        x       : ndarray (3,) [m], position, world frame.
        v       : ndarray (3,) [m/s], velocity, world frame.
        q       : ndarray (4,), attitude quaternion (x, y, z, w), body -> world.
        R       : ndarray (3, 3), attitude DCM, body -> world (same attitude as q).
        Omega   : ndarray (3,) [rad/s], body angular rate. NOT estimated by the EKF: it is the
                  latest (low-pass-filtered) gyro sample, which is what the firmware controllers use.
        a       : ndarray (3,) [m/s^2], acceleration, world frame, gravity removed.
        P       : ndarray (9, 9) or None, covariance of the EKF error state
                  [x(3) m, v_body(3) m/s, attitude error(3) rad]. Only filled if requested.
        pos_std : ndarray (3,) [m], 1-sigma position uncertainty (sqrt of diag(P)[0:3]).
        valid   : bool, False until the first mocap sample (or, with the Flow deck, the first
                  height reading) has been fused, and right after a supervisor reset.
    """
    t: float
    x: np.ndarray
    v: np.ndarray
    q: np.ndarray
    R: np.ndarray
    Omega: np.ndarray
    a: np.ndarray
    pos_std: np.ndarray
    valid: bool
    P: np.ndarray = field(default=None, repr=False)


class CrazyflieEKF:
    """
    The real Crazyflie onboard EKF with SI inputs and outputs.

    Inputs (constructor):
        mocap_mode   : "extpose" (position + attitude, default), "extpos" (position only),
                       or "none" (IMU only; drifts).
        params       : dict, optional, EKF tuning knobs by firmware field name
                       (e.g. {"procNoiseAcc_xy": 1.0}); see firmware.PARAM_NAMES.
        ext_pos_std  : float [m], mocap position noise std (R). Firmware default 0.01.
        ext_quat_std : float [rad], mocap attitude noise std (R). Firmware default 4.5e-3.
        use_flow     : bool, True if the drone carries a Flow deck (optical flow + height
                       sensor). Default False. Works with any mocap_mode, including "none".
        flow_std     : float [pixels], flow noise std (R), the drone's flowdeck.flowStdFixed.
                       Firmware default 2.0. Only used when use_flow is True.
        initial_position : (3,) [m], optional starting guess (else origin, 100 m uncertain in x/y).
        initial_yaw  : float [rad], optional starting yaw guess (0 = facing +x).
        with_covariance : bool, if True each output carries the full 9x9 P (slower).

    Use, once per millisecond:
        ekf.add_imu(acc, gyro)                 # specific force [m/s^2], rate [rad/s], body FLU
        ekf.add_mocap(pos, quat)               # whenever a mocap sample arrives (e.g. 100 Hz)
        ekf.add_flow(dpx, dpy, dt)             # Flow deck only: each flow reading (100 Hz)
        ekf.add_tof(distance)                  # Flow deck only: each height reading (40 Hz)
        est = ekf.step(is_flying)              # -> EstimatorOutput

    Assumptions:
        step() is called every 1 ms with one IMU sample added before it (the firmware's timing).
        IMU samples are already low-pass filtered like the firmware's sensor driver
        (gyro 80 Hz, acc 30 Hz); sensors.ImuModel does that for simulated IMUs.
        `is_flying` is True once the motors spin (firmware supervisor rule).
    """

    DT = 0.001   # [s] estimator tick

    def __init__(self, mocap_mode="extpose", params=None, ext_pos_std=EXT_POS_STD_DEV,
                 ext_quat_std=EXT_QUAT_STD_DEV, initial_position=None, initial_yaw=0.0,
                 with_covariance=False, use_flow=False, flow_std=FLOW_STD_FIXED):
        if mocap_mode not in MOCAP_MODES:
            raise ValueError(f"mocap_mode must be one of {MOCAP_MODES}, got {mocap_mode!r}")
        p = dict(params or {})
        if initial_position is not None:
            p.setdefault("initialX", float(initial_position[0]))
            p.setdefault("initialY", float(initial_position[1]))
            p.setdefault("initialZ", float(initial_position[2]))
        p.setdefault("initialYaw", float(initial_yaw))
        self.mocap_mode = mocap_mode
        self.use_flow = bool(use_flow)
        self.with_covariance = with_covariance
        self.fw = FirmwareEKF(p, ext_pos_std=ext_pos_std, ext_quat_std=ext_quat_std,
                              flow_std=flow_std)
        self._gyro = np.zeros(3)
        self._mocap_seen = self._valid_without_measurements()
        self._resets_seen = 0

    # ---------------- inputs ----------------
    def add_imu(self, acc, gyro):
        """One IMU sample.

        Inputs:
            acc  : (3,) [m/s^2], specific force (what an accelerometer reads; NOT gravity
                   removed: at rest, level, it reads (0, 0, +9.81)), body FLU.
            gyro : (3,) [rad/s], body angular rate, body FLU.
        """
        acc = np.asarray(acc, float)
        gyro = np.asarray(gyro, float)
        self._gyro = gyro
        self.fw.add_imu(acc / GRAVITY, np.degrees(gyro))

    def add_mocap(self, pos, quat_xyzw=None):
        """One mocap sample, fused at the next step().

        Inputs:
            pos       : (3,) [m], position, world frame.
            quat_xyzw : (4,) attitude quaternion (x, y, z, w), body -> world. Required for
                        extPose, ignored for extPos.
        """
        if self.mocap_mode == "none":
            return
        if self.mocap_mode == "extpose":
            if quat_xyzw is None:
                raise ValueError("extpose mode needs a quaternion with each mocap sample")
            self.fw.add_ext_pose(pos, quat_xyzw)
        else:
            self.fw.add_ext_pos(pos)
        self._mocap_seen = True

    def add_flow(self, dpixelx, dpixely, dt):
        """One Flow deck optical flow reading, fused at the next step(). Ignored if use_flow
        is False.

        Inputs:
            dpixelx, dpixely : float [pixels], raw PMW3901 counts accumulated since the last
                               reading, in the driver's axes (what flowdeck_v1v2.c sends).
            dt               : float [s], time since the last reading (0.01 at 100 Hz).
        """
        if self.use_flow:
            self.fw.add_flow(dpixelx, dpixely, dt)

    def add_tof(self, distance):
        """One Flow deck height reading, fused at the next step(). Ignored if use_flow is False.

        Inputs:
            distance : float [m], distance to the floor along the body z axis.
        """
        if self.use_flow:
            self.fw.add_tof(distance)
            self._mocap_seen = True

    def _valid_without_measurements(self):
        return self.mocap_mode == "none" and not self.use_flow

    # ---------------- the 1 kHz tick ----------------
    def step(self, is_flying):
        """Advance the filter by 1 ms and return the new estimate (EstimatorOutput)."""
        self.fw.step(bool(is_flying))
        reset_now = self.fw.n_resets != self._resets_seen
        if reset_now:
            self._resets_seen = self.fw.n_resets
            self._mocap_seen = self._valid_without_measurements()
        return self.output()

    def output(self):
        """The latest estimate, without advancing the filter."""
        fw = self.fw
        q = fw.quat_xyzw
        pd = fw.P_diag
        return EstimatorOutput(
            t=max(fw.now_ms - 1, 0) * self.DT,      # time of the tick just run
            x=fw.position,
            v=fw.velocity_world,
            q=q,
            R=quat_xyzw_to_rot(q),
            Omega=self._gyro.copy(),
            a=fw.acc_world,
            pos_std=np.sqrt(np.maximum(pd[0:3], 0.0)),
            valid=self._mocap_seen,
            P=fw.P if self.with_covariance else None,
        )

    @property
    def n_resets(self):
        """How many times the firmware supervisor has reset the filter."""
        return self.fw.n_resets
