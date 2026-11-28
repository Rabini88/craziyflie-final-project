"""Simple Crazyflie 2.1 Brushless simulator with Lee 2010 geometric (SE(3)) tracking control.

Conventions used throughout the package (see DECISIONS_LOG.md, D2):
    * SI units everywhere: m, s, kg, N, N m, rad, rad/s.
    * Angles in radians.  Degrees appear only in printed text / plot labels.
    * Rotations are direction cosine matrices (DCM, R in SO(3), body -> inertial).
      No Euler angles are used.
    * Inertial frame is z-DOWN (gravity = +g e3), body frame forward-right-down (FRD), as in
      Lee 2010.  `frames.py` converts to the z-up convention used by the Crazyflie firmware.
"""
