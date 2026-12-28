"""
SimEstimator: the one-line plug for any simulator that today feeds its controller the true state.

Before:
    f, M = controller(x, v, R, Omega, ...)              # truth from the simulator
After:
    est = sim_estimator.update(t, x, v, R, Omega, is_flying=True)
    f, M = controller(est.x, est.v, est.R, est.Omega, ...)

SimEstimator makes the IMU and mocap readings (and, with use_flow=True, the Flow deck's optical
flow and height readings) from the true state (sensors.py), runs the real
firmware EKF at its 1 kHz tick (estimator.py) and returns an EstimatorOutput in the same frame
the simulator uses. It works with z-up sims (PyBullet, the firmware) and z-down sims
(Lee 2010 convention: world z-down, body forward-right-down).
"""
import numpy as np

from .estimator import CrazyflieEKF
from .sensors import (ImuModel, MocapModel, ImuNoise, MocapNoise, FlowModel, FlowNoise,
                      TofModel, TofNoise)
from .rotations import (rot_to_quat_xyzw, quat_xyzw_to_rot, vec_zdown_to_zup, rot_zdown_to_zup)


class SimEstimator:
    """
    Inputs (constructor):
        frame       : "zup" (default) or "zdown": the convention of the simulator's state.
        mocap_mode  : "extpose" (default), "extpos" or "none".
        imu_noise   : sensors.ImuNoise, optional.
        mocap_noise : sensors.MocapNoise, optional.
        use_flow    : bool, True to simulate a Flow deck (optical flow + height sensor) and fuse
                      it. Default False. Combine with any mocap_mode ("none" = Flow deck only).
        flow_noise  : sensors.FlowNoise, optional (Flow deck only).
        tof_noise   : sensors.TofNoise, optional (Flow deck only).
        seed        : int, random seed for the sensor noise.
        initial_position, initial_yaw : optional starting guess, in the simulator's frame.
        **ekf_kwargs : passed to CrazyflieEKF (params, ext_pos_std, ext_quat_std, flow_std,
                      with_covariance).

    update() Inputs:
        t           : float [s], simulator time. Must move forward in whole milliseconds
                      (sim step = 1, 2, 5 ... ms). The EKF ticks once per elapsed millisecond.
        x, v        : (3,) [m], [m/s], true position and world velocity.
        R           : (3, 3), true attitude, body -> world.
        Omega       : (3,) [rad/s], true body rate.
        is_flying   : bool, True once the motors are running.
        accel_world : (3,) [m/s^2], optional true acceleration (gravity excluded). If not given,
                      it is the finite difference of v between calls; give it when you have it.
    update() Outputs:
        EstimatorOutput (see estimator.py), in the simulator's frame.

    Assumptions:
        The floor is flat at world z = 0 (the Flow deck measures height above it).
        Between two update() calls the true state is held constant (one IMU sample per ms
        is generated from the latest state). With a 2 ms sim step this is negligible.
    """

    def __init__(self, frame="zup", mocap_mode="extpose", imu_noise=None, mocap_noise=None,
                 seed=0, initial_position=None, initial_yaw=0.0, use_flow=False,
                 flow_noise=None, tof_noise=None, **ekf_kwargs):
        if frame not in ("zup", "zdown"):
            raise ValueError("frame must be 'zup' or 'zdown'")
        self.frame = frame
        rng = np.random.default_rng(seed)
        self.imu = ImuModel(imu_noise or ImuNoise(), rng)
        self.mocap = MocapModel(mocap_noise or MocapNoise(), rng)
        self.use_flow = bool(use_flow)
        self.flow = FlowModel(flow_noise or FlowNoise(), rng) if self.use_flow else None
        self.tof = TofModel(tof_noise or TofNoise(), rng) if self.use_flow else None
        if initial_position is not None:
            initial_position = self._vin(initial_position)
        if frame == "zdown":
            initial_yaw = -initial_yaw          # heading flips sign under P = diag(1, -1, -1)
        self.ekf = CrazyflieEKF(mocap_mode=mocap_mode, initial_position=initial_position,
                                initial_yaw=initial_yaw, use_flow=self.use_flow, **ekf_kwargs)
        self._t_ms = None
        self._v_prev = None
        self.last = None

    # frame conversion (identity for z-up)
    def _vin(self, a):
        return vec_zdown_to_zup(a) if self.frame == "zdown" else np.asarray(a, float)

    def _Rin(self, R):
        return rot_zdown_to_zup(R) if self.frame == "zdown" else np.asarray(R, float)

    _vout, _Rout = _vin, _Rin   # P is its own inverse

    def update(self, t, x, v, R, Omega, is_flying, accel_world=None):
        t_ms = int(round(t * 1000.0))
        x, v, R, Om = self._vin(x), self._vin(v), self._Rin(R), self._vin(Omega)

        if self._t_ms is None:                 # first call: run one tick
            n_ticks, dt = 1, 1e-3
        else:
            n_ticks = t_ms - self._t_ms
            dt = n_ticks * 1e-3
            if n_ticks <= 0:
                return self.last
        if accel_world is not None:
            acc_w = self._vin(accel_world)
        elif self._v_prev is not None:
            acc_w = (v - self._v_prev) / dt
        else:
            acc_w = np.zeros(3)
        self._v_prev = v

        start = (self._t_ms + 1) if self._t_ms is not None else t_ms
        for k in range(n_ticks):
            now_ms = start + k
            acc, gyro = self.imu.read(R, Om, acc_w)
            self.ekf.add_imu(acc, gyro)
            for pos, quat in self.mocap.poll(now_ms, x, R):
                self.ekf.add_mocap(pos, quat)
            if self.use_flow:
                for dpx, dpy, dt_flow in self.flow.poll(now_ms, x, v, R, Om):
                    self.ekf.add_flow(dpx, dpy, dt_flow)
                for dist in self.tof.poll(now_ms, x, R):
                    self.ekf.add_tof(dist)
            out = self.ekf.step(is_flying)
        self._t_ms = start + n_ticks - 1

        if self.frame == "zdown":
            out.x, out.v, out.a, out.Omega = (self._vout(out.x), self._vout(out.v),
                                              self._vout(out.a), self._vout(out.Omega))
            out.R = self._Rout(out.R)
            out.q = rot_to_quat_xyzw(out.R)
            out.pos_std = np.abs(out.pos_std)   # per-axis std is unchanged by the sign flip
        out.t = t
        self.last = out
        return out
