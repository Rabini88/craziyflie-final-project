"""Tests of the simulation against results that we can calculate by hand.

Run: python -m pytest test_sim.py
"""
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "experiments")]

import cfb_world as cw                                  # noqa: E402
import e7_drag_flight                                   # noqa: E402
import sysid_link as sl                                 # noqa: E402
from cfb_params import CFBParams, G                     # noqa: E402

CENTRED = CFBParams(x_CoG=0, y_CoG=0, z_CoG=0, K_D_perp=0, K_D_par=0)


def fly_open_loop(params, speeds, seconds=0.1, velocity=(0, 0, 0)):
    n = round(seconds / 0.001)
    return cw.replay(params, [0, 0, 1], velocity, [0, 0, 0, 1], np.zeros(3),
                     np.tile(np.array(speeds, float), (n, 1)), np.zeros((n, 4)), 0.001)


def test_free_fall():
    _, v, _, _ = fly_open_loop(CENTRED, [0] * 4)
    assert v[-1][2] == pytest.approx(-G * 0.1, rel=1e-3)


def test_hover_speed_carries_the_weight():
    _, v, _, w = fly_open_loop(CENTRED, [CENTRED.hover_speed] * 4)
    assert np.allclose(v[-1], 0, atol=1e-4) and np.allclose(w[-1], 0, atol=1e-4)


@pytest.mark.parametrize("faster, axis, inertia", [
    ((2, 3), 0, "I_xx"),        # left motors faster: positive roll
    ((1, 2), 1, "I_yy"),        # rear motors faster: positive pitch (nose down)
    ((1, 3), 2, "I_zz")])       # M2 and M4 faster: turn left
def test_sign_and_size_of_the_torques(faster, axis, inertia):
    speeds = np.full(4, CENTRED.hover_speed)
    speeds[list(faster)] *= 1.01
    _, _, _, w = fly_open_loop(CENTRED, speeds, 0.02)
    extra = speeds[faster[0]] ** 2 - CENTRED.hover_speed**2
    lever = CENTRED.k_M if axis == 2 else CENTRED.k_F * CENTRED.ell
    assert w[-1][axis] == pytest.approx(2 * extra * lever * 0.02 / getattr(CENTRED, inertia), rel=0.02)


def test_drag_slows_the_drone():
    params = CFBParams(x_CoG=0, y_CoG=0, z_CoG=0)
    _, v, _, _ = fly_open_loop(params, [params.hover_speed] * 4, 0.1, (1.0, 0, 0))
    expected = np.exp(params.K_D_perp * 4 * params.hover_speed / params.m * 0.1)
    assert v[-1][0] == pytest.approx(expected, rel=1e-3)


def test_pendulum_has_the_calculated_period():
    world = cw.PendulumWorld(CENTRED, "A")
    world.release()
    rate = []
    for _ in range(20000):
        world.advance(world.dt)
        rate.append(world.gyro[0])
    world.close()
    rate = np.array(rate)
    up = np.where((rate[:-1] < 0) & (rate[1:] >= 0))[0]
    period = (up[-1] - up[0]) * world.dt / (len(up) - 1)
    expected = 4 * np.pi * np.sqrt(CENTRED.I_xx * world.L / (CENTRED.m * G)) / world.d
    assert period == pytest.approx(expected, rel=0.01)


def test_constant_speed_pass():
    trajectory = e7_drag_flight.make_pass("x", 3.0, 1.0)
    commander = cw.Commander()
    commander.stored[1] = trajectory.polynomials
    commander.play(0.0, 1, reverse=False)
    assert commander.reference(trajectory.duration)[0][0] == pytest.approx(3.0)
    assert commander.reference(trajectory.duration / 2)[1][0] == pytest.approx(1.0)
    times = np.linspace(0, trajectory.duration, 500)
    assert max(abs(commander.reference(t)[2][0]) for t in times) <= e7_drag_flight.MAX_ACC * 1.001


def test_yaml_files_match_the_scripts():
    yaml = pytest.importorskip("yaml")
    files = list((HERE.parent / "experiments" / "config").glob("*.yaml"))
    assert len(files) == 4                                     # + crazyflies_arena_still.yaml (E11)
    for path in files:
        topics = yaml.safe_load(path.read_text())["all"]["firmware_logging"]["custom_topics"]
        for name, topic in topics.items():
            assert len(topic["vars"]) == len(sl.TOPICS[name]) <= 9      # Crazyswarm2's limit
            assert topic["frequency"] == 1000 / sl.PERIOD_MS
