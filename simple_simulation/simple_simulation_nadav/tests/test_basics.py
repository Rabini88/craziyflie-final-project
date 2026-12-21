"""Quick sanity checks. Run from simple_simulation/ with:  python -m pytest"""
import numpy as np
from cfsim.params import DroneParams, G, SimConfig
from cfsim.dynamics import QuadrotorDynamics, IDX_V, IDX_W, IDX_F
from cfsim.mixer import Mixer
from cfsim.rotations import quat_to_rot, euler_to_quat, quat_to_euler
from cfsim.simulator import run_simulation


def test_mixer_round_trip():
    p = DroneParams()
    m = Mixer(p)
    f = np.array([0.09, 0.10, 0.11, 0.095])
    w = m.forces_to_wrench(f)
    assert np.allclose(m.wrench_to_forces(w[0], w[1:]), f)


def test_hover_is_an_equilibrium():
    """4 motors at m*g/4, level drone in the air -> nothing should accelerate."""
    p = DroneParams()
    dyn = QuadrotorDynamics(p)
    x = dyn.initial_state(position=(0, 0, 1.0))
    x[IDX_F] = p.hover_thrust_per_motor
    dx = dyn.derivative(0.0, x, np.full(4, p.hover_thrust_per_motor))
    assert np.allclose(dx[IDX_V], 0.0, atol=1e-12)
    assert np.allclose(dx[IDX_W], 0.0, atol=1e-12)


def test_free_fall():
    p = DroneParams(drag_coeff=0.0)
    dyn = QuadrotorDynamics(p)
    x = dyn.initial_state(position=(0, 0, 5.0))
    dx = dyn.derivative(0.0, x, np.zeros(4))
    assert np.isclose(dx[IDX_V][2], -G)


def test_quaternion_helpers():
    q = euler_to_quat(0.1, -0.2, 0.3)
    assert np.allclose(quat_to_euler(q), [0.1, -0.2, 0.3])
    R = quat_to_rot(q)
    assert np.allclose(R @ R.T, np.eye(3))


def test_short_hover_flight_is_stable():
    res = run_simulation(SimConfig(duration=5.0, trajectory="hover"), verbose=False)
    final_z = res["x"][-1, 2]
    assert abs(final_z - 1.0) < 0.02
