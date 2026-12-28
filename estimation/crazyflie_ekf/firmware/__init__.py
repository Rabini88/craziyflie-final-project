"""
The real Crazyflie EKF (firmware C code), driven from Python in the firmware's own units.

Every line of filter math runs in the firmware's C code (kalman_core.c, mm_position.c,
mm_pose.c, and for the Flow deck mm_flow.c and mm_tof.c, from bitcraze/crazyflie-firmware,
commit d794c5c), compiled into the `cffirmware`
Python module by build_cffirmware.sh. This file only re-creates the *scheduling* that the
firmware's FreeRTOS task does in estimator_kalman.c, which can't be compiled on a PC:

    every 1 ms:
        IMU samples go into the sub-samplers (averaging)
        if 10 ms have passed: kalmanCorePredict(averaged acc, averaged gyro)
        kalmanCoreAddProcessNoise()
        apply any queued measurements (mocap extPos/extPose, Flow deck flow and height)
        kalmanCoreFinalize()
        reset the filter if the state is out of bounds (kalman_supervisor.c)
        kalmanCoreExternalizeState() -> state_t (what the controller reads)

Most users want the SI wrapper `estimation.crazyflie_ekf.CrazyflieEKF` instead of this class.
`FirmwareEKF` takes acc in g and gyro in deg/s, exactly as the drone's sensor task does,
which is what replaying real flight logs needs.
"""
import math
import os
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (os.environ.get("CFFIRMWARE_PATH", ""), os.path.join(_HERE, "build")):
    if _p and _p not in sys.path:
        sys.path.insert(0, _p)
try:
    import cffirmware as cf
except ImportError as e:   # pragma: no cover
    raise ImportError(
        "cffirmware not found. Build it once with "
        "`bash estimation/crazyflie_ekf/firmware/build_cffirmware.sh` "
        "(or set CFFIRMWARE_PATH to the folder holding cffirmware.py)."
    ) from e

GRAVITY = 9.81
PREDICT_RATE_HZ = 100                 # PREDICTION_UPDATE_INTERVAL_MS = 10 in estimator_kalman.c
EXT_POS_STD_DEV = 0.01                # locSrv.extPosStdDev default [m]
EXT_QUAT_STD_DEV = 4.5e-3             # locSrv.extQuatStdDev default [rad]
FLOW_STD_FIXED = 2.0                  # flowdeck.flowStdFixed default [pixels], flowdeck_v1v2.c


def tof_std_dev(distance):
    """Height sensor (VL53L1x) noise std [m] that the Flow deck v2 driver sends with each
    reading (zranger2.c): 2.5 mm at 2.5 m, growing exponentially to 0.2 m at 4 m."""
    exp_point_a, exp_std_a, exp_point_b, exp_std_b = 2.5, 0.0025, 4.0, 0.2
    coeff = math.log(exp_std_b / exp_std_a) / (exp_point_b - exp_point_a)
    return exp_std_a * (1.0 + math.exp(coeff * (distance - exp_point_a)))


# Tunable knobs (fields of kalmanCoreParams_t) -> the firmware param you'd set on the real drone
PARAM_NAMES = {
    "procNoiseAcc_xy": "kalman.pNAcc_xy",
    "procNoiseAcc_z": "kalman.pNAcc_z",
    "procNoiseVel": "kalman.pNVel",
    "procNoisePos": "kalman.pNPos",
    "procNoiseAtt": "kalman.pNAtt",
    "measNoiseGyro_rollpitch": "kalman.mNGyro_rollpitch",
    "measNoiseGyro_yaw": "kalman.mNGyro_yaw",
    "stdDevInitialPosition_xy": "kalman.stdDevInitPos_xy",
    "stdDevInitialPosition_z": "kalman.stdDevInitPos_z",
    "stdDevInitialVelocity": "kalman.stdDevInitVel",
    "stdDevInitialAttitude_rollpitch": "kalman.stdDevInitAtt_rp",
    "stdDevInitialAttitude_yaw": "kalman.stdDevInitAtt_y",
    "initialX": "kalman.initialX", "initialY": "kalman.initialY",
    "initialZ": "kalman.initialZ", "initialYaw": "kalman.initialYaw",
}


class FirmwareEKF:
    """
    The firmware EKF with the firmware's own units and timing.

    Inputs:
        params       : dict, optional. Overrides for kalmanCoreParams_t fields (keys of
                       PARAM_NAMES), e.g. {"procNoiseAcc_xy": 1.0}. Others keep firmware defaults.
        ext_pos_std  : float [m], mocap position noise std used in updates (R).
        ext_quat_std : float [rad], mocap attitude noise std used in extPose updates (R).
        flow_std     : float [pixels], Flow deck flow noise std used in flow updates (R),
                       the drone's flowdeck.flowStdFixed.
        start_ms     : int [ms], time of the first step().
    Assumptions:
        step() is called exactly once per millisecond, like the firmware task.
    """

    def __init__(self, params=None, ext_pos_std=EXT_POS_STD_DEV, ext_quat_std=EXT_QUAT_STD_DEV,
                 flow_std=FLOW_STD_FIXED, start_ms=0):
        self.params = cf.kalmanCoreParams_t()
        cf.kalmanCoreDefaultParams(self.params)
        for k, v in (params or {}).items():
            if not hasattr(self.params, k):
                raise KeyError(f"unknown EKF parameter {k!r}")
            setattr(self.params, k, float(v))
        self.ext_pos_std = ext_pos_std
        self.ext_quat_std = ext_quat_std
        self.flow_std = flow_std

        self.core = cf.kalmanCoreData_t()
        self.acc_sub = cf.Axis3fSubSampler_t()
        self.gyro_sub = cf.Axis3fSubSampler_t()
        cf.axis3fSubSamplerInit(self.acc_sub, GRAVITY)            # g      -> m/s^2
        cf.axis3fSubSamplerInit(self.gyro_sub, math.pi / 180.0)  # deg/s -> rad/s
        cf.kalmanCoreInit(self.core, self.params, start_ms)

        self.now_ms = start_ms
        self.next_predict_ms = start_ms
        self.state = cf.state_t()
        self._acc_latest = cf.Axis3f()
        self._gyro_latest = cf.Axis3f()     # deg/s, used by the flow update (estimator_kalman.c)
        self._pending = []
        self.n_resets = 0

    # ---------------- inputs ----------------
    def add_imu(self, acc_g, gyro_dps):
        """One IMU sample (1 kHz). acc [g] and gyro [deg/s], body frame, after the sensor LPF."""
        a = cf.Axis3f(); a.x, a.y, a.z = (float(v) for v in acc_g)
        w = cf.Axis3f(); w.x, w.y, w.z = (float(v) for v in gyro_dps)
        cf.axis3fSubSamplerAccumulate(self.acc_sub, a)
        cf.axis3fSubSamplerAccumulate(self.gyro_sub, w)
        self._acc_latest = a
        self._gyro_latest = w

    def add_ext_pos(self, pos):
        """Queue a mocap position [m], world frame (extPos). Applied in the next step()."""
        self._pending.append(("pos", np.asarray(pos, float), None))

    def add_ext_pose(self, pos, quat_xyzw):
        """Queue a mocap pose (extPose): position [m] + attitude quaternion (x, y, z, w)."""
        self._pending.append(("pose", np.asarray(pos, float), np.asarray(quat_xyzw, float)))

    def add_flow(self, dpixelx, dpixely, dt):
        """Queue a Flow deck flow reading: accumulated pixels in x and y since the last reading
        (raw PMW3901 counts, after the driver's axis flip) over dt [s]."""
        self._pending.append(("flow", (float(dpixelx), float(dpixely), float(dt)), None))

    def add_tof(self, distance):
        """Queue a Flow deck height reading [m] along the body z axis. Its noise std is set
        the way the driver does it (tof_std_dev)."""
        self._pending.append(("tof", float(distance), None))

    # ---------------- the 1 kHz loop ----------------
    def step(self, quad_is_flying):
        """Run one iteration of the estimator task (1 ms). Returns the firmware state_t."""
        now = self.now_ms
        if now >= self.next_predict_ms:
            cf.axis3fSubSamplerFinalize(self.acc_sub)
            cf.axis3fSubSamplerFinalize(self.gyro_sub)
            cf.kalmanCorePredict(self.core, self.params, self.acc_sub.subSample,
                                 self.gyro_sub.subSample, now, bool(quad_is_flying))
            self.next_predict_ms = now + 1000 // PREDICT_RATE_HZ

        cf.kalmanCoreAddProcessNoise(self.core, self.params, now)

        for kind, pos, quat in self._pending:
            if kind == "flow":
                m = cf.flowMeasurement_t()
                m.dpixelx, m.dpixely, m.dt = pos
                m.stdDevX = m.stdDevY = self.flow_std
                cf.kalmanCoreUpdateWithFlow(self.core, m, self._gyro_latest)
            elif kind == "tof":
                m = cf.tofMeasurement_t()
                m.distance = pos
                m.stdDev = tof_std_dev(pos)
                cf.kalmanCoreUpdateWithTof(self.core, m)
            elif kind == "pos":
                m = cf.positionMeasurement_t()
                m.x, m.y, m.z = (float(v) for v in pos)
                m.stdDev = self.ext_pos_std
                cf.kalmanCoreUpdateWithPosition(self.core, m)
            else:
                m = cf.poseMeasurement_t()
                m.x, m.y, m.z = (float(v) for v in pos)
                q = cf.quaternion_t()
                q.x, q.y, q.z, q.w = (float(v) for v in quat)
                m.quat = q
                m.stdDevPos = self.ext_pos_std
                m.stdDevQuat = self.ext_quat_std
                cf.kalmanCoreUpdateWithPose(self.core, m)
        self._pending.clear()

        cf.kalmanCoreFinalize(self.core)

        if not self._within_bounds():
            # kalman_supervisor.c: the firmware resets the whole filter in this case
            cf.kalmanCoreInit(self.core, self.params, now)
            self.n_resets += 1

        cf.kalmanCoreExternalizeState(self.core, self.state, self._acc_latest)
        self.now_ms += 1
        return self.state

    def _within_bounds(self, max_position=100.0, max_velocity=10.0):
        """Port of kalmanSupervisorIsStateWithinBounds() (kalman_supervisor.c)."""
        for i in range(3):
            if abs(cf.kalmanCoreGetS(self.core, cf.KC_STATE_X + i)) > max_position:
                return False
            if abs(cf.kalmanCoreGetS(self.core, cf.KC_STATE_PX + i)) > max_velocity:
                return False
        return True

    # ---------------- outputs ----------------
    @property
    def position(self):
        """[m], world frame."""
        s = self.state.position
        return np.array([s.x, s.y, s.z])

    @property
    def velocity_world(self):
        """[m/s], world frame."""
        s = self.state.velocity
        return np.array([s.x, s.y, s.z])

    @property
    def quat_xyzw(self):
        """Attitude quaternion (x, y, z, w), body -> world."""
        q = self.state.attitudeQuaternion
        return np.array([q.x, q.y, q.z, q.w])

    @property
    def acc_world(self):
        """Acceleration [m/s^2], world frame, gravity removed (firmware state.acc is in g)."""
        a = self.state.acc
        return GRAVITY * np.array([a.x, a.y, a.z])

    @property
    def S(self):
        """Internal 9-state: [x y z  px py pz (BODY velocity)  d0 d1 d2 (attitude error)]."""
        return np.array([cf.kalmanCoreGetS(self.core, i) for i in range(cf.KC_STATE_DIM)])

    @property
    def P(self):
        """9x9 covariance matrix, same ordering as S."""
        n = cf.KC_STATE_DIM
        return np.array([[cf.kalmanCoreGetP(self.core, i, j) for j in range(n)] for i in range(n)])

    @property
    def P_diag(self):
        return np.array([cf.kalmanCoreGetP(self.core, i, i) for i in range(cf.KC_STATE_DIM)])

    @property
    def R(self):
        """Attitude as a rotation matrix (body -> world)."""
        return np.array([[cf.kalmanCoreGetR(self.core, i, j) for j in range(3)] for i in range(3)])


# Old name, kept so earlier scripts keep working.
CrazyflieEKF = FirmwareEKF

__all__ = ["FirmwareEKF", "cf", "PARAM_NAMES", "GRAVITY", "EXT_POS_STD_DEV", "EXT_QUAT_STD_DEV",
           "FLOW_STD_FIXED", "tof_std_dev"]
