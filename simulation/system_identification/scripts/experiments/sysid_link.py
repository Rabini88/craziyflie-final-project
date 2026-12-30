"""Shared helpers for the lab scripts: Crazyswarm2 link, recording, motor override.

Everything that touches the drone or the log files lives here, so the safety
code is written (and tested) only once. In simulation, ../simulation/run_sim.py
replaces `open_swarm` and `console`, and the lab scripts run unchanged.

Units: raw firmware units are kept in the CSV files, and every column name
carries its unit (rpm, mV, deg/s, g). Conversion to SI happens in ../analysis/.
"""
import csv
import json
import re
import time
from datetime import datetime
from pathlib import Path

DATA_DIR = Path(__file__).resolve().parents[2] / "data"
SOURCE = "crazyswarm2"      # run_sim.py changes it to "simulation"

RPM_INVALID = 65535         # the firmware's marker for "no RPM value"
VBAT_MIN_MV = 3300          # stop limit under load, protocol section 3.1
HEARTBEAT = "motorGuard.hb"  # parameter of our firmware with the automatic stop
HEARTBEAT_S = 0.1           # the drone stops the motors after 0.5 s without a change
ARMED_BIT = 2               # Status.SUPERVISOR_INFO_IS_ARMED

# Columns of each log topic, in the order of the variables in config/*.yaml.
# Crazyswarm2 allows at most 9 variables (and 26 bytes) in one topic.
TOPICS = {
    "motors": ["pwm1", "pwm2", "pwm3", "pwm4",
               "n1_rpm", "n2_rpm", "n3_rpm", "n4_rpm", "vbat_mV"],
    "imu": ["gyro_x_deg_s", "gyro_y_deg_s", "gyro_z_deg_s", "acc_x_g", "acc_y_g", "acc_z_g"],
    "att": ["qx", "qy", "qz", "qw"],
    "posvel": ["x_m", "y_m", "z_m", "vx_m_s", "vy_m_s", "vz_m_s"],
    # Added for the estimation team (protocol section 3.3). Optional: recorded
    # when the server's yaml file has them, never required to start a run.
    "flow": ["flow_x_px", "flow_y_px", "squal", "outliers", "zrange_mm"],
    "locpos": ["rx_x_m", "rx_y_m", "rx_z_m"],
    "locquat": ["rx_qx", "rx_qy", "rx_qz", "rx_qw"],
}
OPTIONAL_TOPICS = {"flow", "locpos", "locquat"}
PERIOD_MS = 10              # all topics run at 100 Hz


class SafetyStop(RuntimeError):
    """Raised when a run must end now (low battery, dead motor, lost link)."""


# --------------------------------------------------------------------------
# Talking to the person
# --------------------------------------------------------------------------
class Console:
    """Questions to the person in the lab. `key` lets the simulation answer them."""

    def ask_float(self, text, key):
        while True:
            try:
                return float(input(text).strip().replace(",", "."))
            except ValueError:
                print("Please type a number.")

    def wait_enter(self, text, key):
        input(text)

    def confirm(self, text, word):
        """Continue only if the exact word is typed."""
        print("\n" + text)
        if input(f"Type {word} to continue: ").strip() != word:
            raise SystemExit("Cancelled.")


console = Console()


# --------------------------------------------------------------------------
# Crazyswarm2
# --------------------------------------------------------------------------
def open_swarm():
    """Connect to the running Crazyswarm2 server. Returns (swarm, log message type)."""
    try:
        from crazyflie_py import Crazyswarm
        from crazyflie_interfaces.msg import LogDataGeneric
        from rclpy.signals import uninstall_signal_handlers
    except ImportError as exc:
        raise SystemExit(f"{exc}\nCrazyswarm2 was not found. Run `source /opt/ros/jazzy/setup.bash` "
                         "(and your workspace) first. For a rehearsal without a drone use "
                         "../simulation/run_sim.py.") from exc
    print("Waiting for the Crazyswarm2 server ...")
    swarm = Crazyswarm()
    # IMPORTANT: by default Ctrl+C shuts ROS down at once, and then the command
    # that stops the motors can no longer be sent. Without ROS's own handler,
    # Ctrl+C is a normal KeyboardInterrupt and our cleanup code still works.
    uninstall_signal_handlers()
    return swarm, LogDataGeneric


class Link:
    """One drone behind the Crazyswarm2 server."""

    def __init__(self):
        swarm, self.msg_type = open_swarm()
        if len(swarm.allcfs.crazyflies) != 1:
            raise SystemExit("Enable exactly one drone in the crazyflies yaml file.")
        self.cf = swarm.allcfs.crazyflies[0]
        self._time = swarm.timeHelper

    def sleep(self, seconds):
        """Wait, while log messages keep arriving."""
        self._time.sleep(seconds)

    def time(self):
        return self._time.time()


class Recorder:
    """Record log topics to memory, then to one CSV file per topic.

    Rows: t_ms (the drone's clock), label, then the columns of TOPICS, then
    pc_rx_s, the computer's clock when the sample arrived (for the radio delay
    and loss that a filter running on the computer would see).
    `label` marks the part of the run. The computer sets it, so it can be a few
    samples late. For exact step times use the logged PWM, never the label.
    """
    on_label = None         # used by the simulation only

    def __init__(self, link, topics):
        self.link = link
        self.rows = {topic: [] for topic in topics}
        self._label = ""
        for topic in topics:
            link.cf.node.create_subscription(
                link.msg_type, f"{link.cf.prefix}/{topic}",
                lambda msg, topic=topic: self._on_data(topic, msg), 100)
        deadline = link.time() + 5
        required = [t for t in topics if t not in OPTIONAL_TOPICS]
        while not all(self.rows[t] for t in required):
            if link.time() > deadline:
                missing = [t for t in required if not self.rows[t]]
                raise SafetyStop(f"No data on the topics {missing}. Was the server started with "
                                 "the right yaml file from config/?")
            link.sleep(0.02)

    def _on_data(self, topic, msg):
        if len(msg.values) != len(TOPICS[topic]):
            raise SafetyStop(f"Topic {topic} has {len(msg.values)} values and not "
                             f"{len(TOPICS[topic])}. The yaml file and TOPICS do not match.")
        self.rows[topic].append([msg.timestamp, self._label, *msg.values, time.time()])

    @property
    def label(self):
        return self._label

    @label.setter
    def label(self, value):
        self._label = value
        if Recorder.on_label:
            Recorder.on_label(value)

    def flush(self):
        """Read the old messages that waited while a question was on the screen."""
        self.link.sleep(0.3)

    def latest(self, topic):
        """Newest sample as a dict {column: value}."""
        return dict(zip(["t_ms", "label"] + TOPICS[topic] + ["pc_rx_s"], self.rows[topic][-1]))

    def select(self, topic, label):
        """All samples of a topic with this label, as a list of dicts."""
        names = ["t_ms", "label"] + TOPICS[topic] + ["pc_rx_s"]
        return [dict(zip(names, r)) for r in self.rows[topic] if r[1] == label]

    def lost_percent(self, topic):
        """Percentage of samples lost on the radio, from the drone's timestamps."""
        rows = self.rows[topic]
        if len(rows) < 2:
            return 100.0
        expected = (rows[-1][0] - rows[0][0]) / PERIOD_MS + 1
        return max(0.0, 100.0 * (1 - len(rows) / expected))

    def save(self, base):
        """Write <base>_<topic>.csv for every topic."""
        for topic, rows in self.rows.items():
            if topic in OPTIONAL_TOPICS and not rows:
                continue        # not in this yaml file
            write_csv(f"{base}_{topic}.csv", ["t_ms", "label"] + TOPICS[topic] + ["pc_rx_s"], rows)
            print(f"Saved {len(rows)} samples of {topic} ({self.lost_percent(topic):.1f} % lost)")


class MotorOverride:
    """Direct motor commands, for the bench only. Always use it in a `with` block.

    WARNING: while motorPowerSet.enable is not 0, neither disarming, nor the
    emergency stop, nor losing the radio, nor closing the Crazyswarm2 server
    stops the motors. Leaving the `with` block (also by Ctrl+C or an error) sets
    it back to 0 and checks the logged PWM.

    The independent stop is in our own firmware (motorGuard): the drone switches
    the motors off when the heartbeat sent by hold() stops for 0.5 s (lost radio,
    server or script), after 30 s, or after 4 s above PWM 56000. This class
    refuses to start on a firmware without it.
    """

    def __init__(self, link, recorder):
        self._link, self._rec = link, recorder
        self.running = False
        self._beat, self._beat_time, self._on_time = 0, 0.0, 0.0
        self._watch = None

    def __enter__(self):
        known = getattr(self._link.cf, "paramTypeDict", None)
        if known is not None and HEARTBEAT not in known:
            raise SafetyStop("This firmware has no automatic stop (motorGuard). Do not run the motors.")
        ensure_motors_off(self._link, self._rec)
        return self

    def __exit__(self, *_exc):
        while True:
            try:
                return self.stop()
            except KeyboardInterrupt:
                print("Still stopping the motors ...")   # impatient Ctrl+C

    def heartbeat(self):
        """Tell the drone that the script is alive, at most every HEARTBEAT_S."""
        now = self._link.time()
        if now - self._beat_time >= HEARTBEAT_S:
            self._beat, self._beat_time = (self._beat + 1) % 256, now
            self._link.cf.setParam(HEARTBEAT, self._beat)

    def command(self, pwm):
        """Send the same command (0 to 65535) to all four motors."""
        self._link.cf.setParam("motorPowerSet.m1", int(pwm))
        if not self.running:
            self._on_time = self._link.time()
            self.running = True        # before sending: from here a stop is needed
            self._link.sleep(0.1)       # m1 must arrive before enable
            self._link.cf.setParam("motorPowerSet.enable", 2)

    def stop(self):
        """Set the override to 0, and repeat until the logged PWM is 0."""
        deadline = self._link.time() + 3
        while self._link.time() < deadline:
            self._link.cf.setParam("motorPowerSet.enable", 0)
            seen = len(self._rec.rows["motors"])
            self._link.sleep(0.25)
            new = self._rec.rows["motors"][seen:][-5:]
            if len(new) == 5 and all(row[2 + i] == 0 for row in new for i in range(4)):
                self.running = False
                return
        print("\a\n" + "!" * 62
              + "\n!!! STOP NOT CONFIRMED. UNPLUG THE CRAZYRADIO, STAY CLEAR. !!!\n"
              + "!" * 62)

    def hold(self, seconds):
        """Wait, and raise SafetyStop on low battery, dead motor or lost link."""
        end = self._link.time() + seconds
        bad_since = None
        # One watch for the whole run: many short holds must also notice 0.5 s of silence.
        watch = self._watch = self._watch or Silence(self._link, self._rec, "motors")
        while self._link.time() < end:
            self.heartbeat()
            self._link.sleep(min(0.02, max(0.001, end - self._link.time())))
            watch.check()
            sample = self._rec.latest("motors")
            if self._link.time() - self._on_time > 0.7 and all(sample[f"pwm{i}"] == 0 for i in range(1, 5)):
                raise SafetyStop("The drone switched the motors off by itself (automatic stop).")
            if 0 < sample["vbat_mV"] < VBAT_MIN_MV:
                raise SafetyStop(f"Battery low under load: {sample['vbat_mV']:.0f} mV.")
            speeds = [sample[f"n{i}_rpm"] for i in range(1, 5)]
            if any(n == 0 or n == RPM_INVALID for n in speeds):
                bad_since = bad_since or self._link.time()
                if self._link.time() - bad_since > 1.0:
                    raise SafetyStop(f"A motor gives no speed for 1 s: {speeds} RPM.")
            else:
                bad_since = None


class Silence:
    """Raise SafetyStop when a topic gives nothing new for 0.5 s."""

    def __init__(self, link, recorder, topic):
        self._link, self._rows, self._topic = link, recorder.rows[topic], topic
        self._count, self._since = len(self._rows), link.time()

    def check(self):
        if len(self._rows) != self._count:
            self._count, self._since = len(self._rows), self._link.time()
        elif self._link.time() - self._since > 0.5:
            raise SafetyStop(f"No {self._topic} data for 0.5 s.")


def ensure_motors_off(link, recorder):
    """Turn the override off, and check that fresh data arrives and the motors get no command."""
    link.cf.setParam("motorPowerSet.enable", 0)
    recorder.flush()                    # old messages can wait in the queue, so count only after this
    for topic in recorder.rows:
        seen = len(recorder.rows[topic])
        link.sleep(0.3)
        if topic not in OPTIONAL_TOPICS and len(recorder.rows[topic]) - seen < 10:
            raise SafetyStop(f"No fresh {topic} data from the drone. The motors were not started.")
    sample = recorder.latest("motors")
    if any(sample[f"pwm{i}"] != 0 for i in range(1, 5)):
        raise SafetyStop("The motors get a command although nothing was started. Stay clear.")


# --------------------------------------------------------------------------
# Files
# --------------------------------------------------------------------------
def add_config_arg(parser):
    parser.add_argument("--config", required=True,
                        help="name of the drone configuration, for example CFB-A")
    return parser


def run_base(experiment, config, suffix):
    """Return data/<experiment>_<config>_<date-time>_<suffix>, without extension."""
    if not re.fullmatch(r"[A-Za-z0-9-]+", config):
        raise SystemExit("--config may contain only letters, digits and '-'.")
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")[:-4]
    return DATA_DIR / f"{experiment}_{config}_{stamp}_{suffix}"


def write_csv(path, header, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)


def save_info(base, experiment, config, status="ok", **extra):
    """Save <base>.json. The analysis uses only runs whose status is "ok"."""
    info = {"experiment": experiment, "config": config, "status": status, "source": SOURCE,
            "saved_at": datetime.now().isoformat(timespec="seconds"), **extra}
    Path(f"{base}.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
    print(f"Saved {base}.json (status: {status})")


def mean_valid(samples, column):
    """Mean of a column, without invalid RPM samples. NaN if nothing is left."""
    values = [s[column] for s in samples
              if not (column.endswith("_rpm") and s[column] == RPM_INVALID)]
    return sum(values) / len(values) if values else float("nan")


def run_main(main):
    """Run a script's main() and turn a safety stop into a clear message."""
    try:
        main()
    except SafetyStop as exc:
        raise SystemExit(f"STOPPED: {exc}")
    except KeyboardInterrupt:
        raise SystemExit("Stopped with Ctrl+C.")
