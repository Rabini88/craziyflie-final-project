"""
estimation.crazyflie_ekf: the real Crazyflie onboard EKF as a Python module any sim can call.

    from estimation.crazyflie_ekf import SimEstimator      # easiest: feed it the sim's true state
    from estimation.crazyflie_ekf import CrazyflieEKF      # direct: feed it IMU + mocap yourself

Optional Flow deck (optical flow + height sensor): SimEstimator(..., use_flow=True).

Interface (inputs, outputs, frames, units): estimation/INTERFACE.md.
Build the firmware bindings once first: bash estimation/crazyflie_ekf/firmware/build_cffirmware.sh
"""
from .estimator import CrazyflieEKF, EstimatorOutput, MOCAP_MODES
from .adapter import SimEstimator
from .sensors import (ImuModel, ImuNoise, MocapModel, MocapNoise, FlowModel, FlowNoise, TofModel,
                      TofNoise)
from .firmware import FirmwareEKF, PARAM_NAMES

__all__ = ["CrazyflieEKF", "EstimatorOutput", "MOCAP_MODES", "SimEstimator", "ImuModel",
           "ImuNoise", "MocapModel", "MocapNoise", "FlowModel", "FlowNoise", "TofModel", "TofNoise",
           "FirmwareEKF", "PARAM_NAMES"]
