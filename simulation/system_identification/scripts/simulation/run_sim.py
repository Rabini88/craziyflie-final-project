"""Run an experiment in PyBullet instead of in the lab.

It starts the REAL lab script from ../experiments/, but connects it to a simulated
drone. So this is also the rehearsal of the script, and the files it writes have
exactly the format of the real ones. ROS and Crazyswarm2 are not needed.

Run:    python run_sim.py E5              one experiment (E1 to E10)
        python run_sim.py all             all of them, about 5 minutes
        python run_sim.py E8 --gui        watch it in the PyBullet window, in real time
        python run_sim.py E8 --params ../../results/CFB-A/params.json --config CFB-A
                                          use our measured parameters
Output: ../../data_sim/. Older simulated files of the same experiment and
        configuration are replaced. Files in ../../data/ are never touched.
"""
import argparse
import importlib
import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "experiments"))

import cfb_world as cw                                      # noqa: E402
import sysid_link as sl                                     # noqa: E402
from cfb_params import CFBParams, load_params, to_dict      # noqa: E402

DATA_SIM = HERE.parents[1] / "data_sim"

# experiment -> (script, world, [arguments of every run])
PLAN = {
    "E1": ("e1_mass_cog", None, [[]]),
    "E2": ("e2_geometry", None, [[]]),
    "E3": ("e3_pendulum", "pendulum", [["--position", p] for p in ("rod", "A", "B", "C")]),
    "E4": ("e4_thrust_map", "rig", [["--sweep", s] for s in ("up", "down", "up", "max")]),
    "E5": ("e5_motor_step", "rig", [["--series", s] for s in "12"]),
    "E6": ("e6_yaw_flight", "flight", [["--flight", f] for f in "123"]),
    "E7": ("e7_drag_flight", "flight", [["--axis", a] for a in "xyz"]),
    "E8": ("e8_validation", "flight", [["--test", t] for t in ("hover", "step_x", "step_z", "yaw", "estimation")]),
    "E9": ("e9_imu_noise", "table", [[]]),
    "E10": ("e10_flow_deck", "flow_held", [["--part", p] for p in "AB"]),
}


class SimDrone:
    """The part of crazyflie_py.Crazyflie that our scripts use."""
    prefix = "/cfb"

    def __init__(self, world):
        self.world = world
        self.node = SimpleNamespace(create_subscription=self._subscribe)

    def _subscribe(self, _type, topic, callback, _depth):
        self.world.subscribers.setdefault(topic.split("/")[-1], []).append(
            lambda t_ms, values: callback(SimpleNamespace(timestamp=t_ms, values=values)))

    def _send(self, action):
        """Every command arrives after the radio delay."""
        self.world.schedule(self.world.rng.uniform(0.010, 0.030), action)

    def setParam(self, name, value):
        attribute = {"motorPowerSet.enable": "override", "motorPowerSet.m1": "override_pwm",
                     "motorGuard.hb": "heartbeat"}.get(name)
        if attribute:
            self._send(lambda: setattr(self.world, attribute, int(value)))
        elif name != "kalman.resetEstimation":
            raise KeyError(f"The simulation does not know the parameter {name}.")

    def arm(self, arm=True):
        def action():
            self.world.armed = arm
            if not arm:
                self.world.flying = False
        self._send(action)

    def emergency(self):
        self.arm(False)

    def get_status(self):
        return {"supervisor": sl.ARMED_BIT if self.world.armed else 0}

    def takeoff(self, targetHeight, duration):
        self._send(lambda: self.world.start_flight(targetHeight, duration))

    def land(self, targetHeight, duration):
        def action():
            c, t = self.world.commander, self.world.t
            pos, yaw = c.reference(t)[0], c.reference(t)[3]
            c.move(t, [pos[0], pos[1], targetHeight], yaw, duration, relative=False)
        self._send(action)

    def goTo(self, goal, yaw, duration, relative=False):
        self._send(lambda: self.world.commander.move(self.world.t, goal, yaw, duration, relative))

    def uploadTrajectory(self, number, _offset, trajectory):
        self.world.commander.stored[number] = trajectory.polynomials

    def startTrajectory(self, number, timescale=1.0, reverse=False, relative=True):
        assert timescale == 1.0 and relative
        self._send(lambda: self.world.commander.play(self.world.t, number, reverse))


class SimConsole:
    """Answers the questions of the lab scripts, with realistic reading errors."""

    def __init__(self, params, world, seed):
        self.par, self.world = params, world
        self.rng = np.random.default_rng(seed + 1000)
        self.film = {}

    def confirm(self, text, word):
        pass

    def wait_enter(self, text, key):
        if key == "rehang":
            self.world.hang()
        elif key == "release":
            self.world.release()
            if self.world.position == "rod":
                self.film_rod()

    def film_rod(self):
        """Film 30 oscillations at 60 frames per second: find the peaks of the angle."""
        times, rates = [], []
        while len(times) < 60 / self.world.dt:
            self.world.advance(self.world.dt)
            times.append(self.world.t)
            rates.append(self.world.gyro[2])
        r = np.array(rates)
        i = np.where((r[:-1] > 0) & (r[1:] <= 0))[0]            # rate crosses zero: a peak
        peaks = np.array(times)[i] + self.world.dt * r[i] / (r[i] - r[i + 1])
        self.film = {"start": round(peaks[0] * 60), "end": round(peaks[30] * 60)}

    def ask_float(self, text, key):
        value = self.answer(key)
        print(f"{text}{value}")
        return value

    def answer(self, key):
        par, rng = self.par, self.rng
        caliper = lambda metres: round(metres * 1000 + rng.normal(0, 0.03), 2)     # noqa: E731
        if key in ("mass", "R_f", "R_l"):
            return cw.weigh_on_feet(par, {"mass": "all", "R_f": "front", "R_l": "left"}[key], rng)
        if key.startswith("part "):
            shares = {"battery": 10.5, "decks": 1.6, "guards": 3.0, "markers": 0.4}
            shares["bare drone"] = round(par.m * 1000 - sum(shares.values()), 2)
            return shares[key[5:]]
        if key in ("a_x", "a_y"):
            return round(2 * par.ell * 1000 + rng.normal(0, 0.1), 1)
        if key == "shaft":
            return 1.0
        if key in ("d13", "d24"):
            return caliper(2 * par.ell * 2**0.5 + 0.001)
        if key.startswith("s"):
            return caliper(2 * par.ell + 0.001)
        if key == "prop":
            return caliper(2 * par.R_p)
        if key == "d":
            return round(self.world.d * 1000 + rng.normal(0, 0.1), 1)
        if key == "L":
            return round(self.world.L * 1000 + rng.normal(0, 0.5), 1)
        if key == "photo_angle":
            return round(self.world.photo_angle() + rng.normal(0, 0.2), 1)
        if key.startswith("rod_"):
            rod = self.world.ROD
            return {"rod_mass": rod["mass"], "rod_length": rod["length"],
                    "rod_diameter": 2 * rod["radius"]}[key] * 1000
        if key == "fps":
            return 60
        if key.startswith("frame_"):
            return self.film[key[6:]]
        if key == "temp":
            return 22.0
        if key == "pressure":
            return 1013.0
        if key == "R0":
            self.world.advance(0.5)
            return self.world.scale_mean()
        if key.startswith("L") and key[1:].isdigit():
            return self.world.scale_mean(key)
        raise KeyError(f"The simulation has no answer for {key!r}.")


def make_world(kind, params, run_args, **kw):
    if kind is None:
        return None
    if kind == "pendulum":
        return cw.PendulumWorld(params, run_args[1], **kw)
    return {"rig": cw.RigWorld, "flight": cw.FlightWorld, "table": cw.TableWorld,
            "flow_held": cw.FlowHeldWorld}[kind](params, **kw)


def run_experiment(name, params, config, gui=False, seed=0, extra=()):
    """Run all lab commands of one experiment against the simulated drone."""
    script_name, kind, runs = PLAN[name]
    script = importlib.import_module(script_name)
    DATA_SIM.mkdir(parents=True, exist_ok=True)
    for old in DATA_SIM.glob(f"{name}_{config}_*"):
        old.unlink()
    for number, run_args in enumerate(runs):
        run_args = [*run_args, *extra]
        print(f"\n===== {name} (SIMULATION): {script_name}.py {' '.join(run_args)}")
        kw = {"seed": seed + 97 * number + 7 * int(name[1]), "gui": gui}
        world = make_world(kind, params, run_args, **kw)
        time_helper = world and SimpleNamespace(sleep=world.advance, time=lambda w=world: w.t)
        swarm = world and SimpleNamespace(
            allcfs=SimpleNamespace(crazyflies=[SimDrone(world)]), timeHelper=time_helper)
        sl.DATA_DIR, sl.SOURCE = DATA_SIM, "simulation"
        sl.open_swarm = lambda s=swarm: (s, None)
        sl.console = SimConsole(params, world, kw["seed"])
        sl.Recorder.on_label = staticmethod(world.on_label) if world else None
        try:
            script.main(["--config", config, *run_args])
        finally:
            if world:
                world.close()
    truth = DATA_SIM / f"truth_{config}.json"
    truth.write_text(json.dumps(to_dict(params), indent=2), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("experiment", choices=[*PLAN, "all"])
    parser.add_argument("--config", default="SIM", help="name used in the file names (default SIM)")
    parser.add_argument("--params", help="params.json from the analysis (default: literature values)")
    parser.add_argument("--gui", action="store_true", help="show the PyBullet window, in real time")
    parser.add_argument("--seed", type=int, default=0, help="other random errors")
    args = parser.parse_args()
    params = load_params(args.params) if args.params else CFBParams()
    started = time.time()
    for name in PLAN if args.experiment == "all" else [args.experiment]:
        run_experiment(name, params, args.config, args.gui, args.seed)
    print(f"\nDone in {time.time() - started:.0f} s. Files are in {DATA_SIM}")


if __name__ == "__main__":
    main()
