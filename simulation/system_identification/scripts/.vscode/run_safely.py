"""Run a lab script from a VS Code button, so that it can always finish its motor stop.

VS Code's Stop button kills a script at once (SIGKILL), and closing the terminal ends
it too. Then a script cannot switch the motors off. So the script runs under a separate
"keeper" process that VS Code does not know. This window only passes text back and
forth. When the window goes away, the keeper sends the script a Ctrl+C, and the script
runs its own stop procedure.

The Crazyradio unplugged, or this computer crashing: only the automatic stop in our own
firmware covers that (the drone stops the motors after 0.5 s without a heartbeat).

    run_safely.py s0 | check | spin | stop | s1 | compare | e4up | e4down | e4autoup | e4autodown | e4demo
"""
import fcntl
import os
import pty
import pwd
import select
import signal
import socket
import subprocess
import sys
import termios
import time
from pathlib import Path

HOME = Path(pwd.getpwuid(os.getuid()).pw_dir)
EXPERIMENTS = Path(__file__).resolve().parents[1] / "experiments"
SIM2REAL = HOME / "crazyflie-sim2real"
SLOW = [str(SIM2REAL / ".venv/bin/python"), "-u", str(HOME / "crazyflie-e4-stop/slow_spin.py")]
ROS = ["/bin/bash", "-c", 'source /opt/ros/jazzy/setup.bash && source "$0" && exec "$@"',
       str(SIM2REAL / "ros2_ws/install/setup.bash")]
SERVER = ["ros2", "launch", "crazyflie", "launch.py", "mocap:=False", "teleop:=False",
          f"crazyflies_yaml_file:={EXPERIMENTS / 'config/crazyflies_bench.yaml'}"]
COMMANDS = {
    "s0": ROS + ["/usr/bin/python3", "-u", str(Path(__file__).resolve()), "--s0"],
    "s1": ROS + ["/usr/bin/python3", "-u", str(Path(__file__).resolve()), "--s1"],
    "compare": ROS + ["/usr/bin/python3", "-u", str(Path(__file__).resolve()), "--compare"],
    "e4up": ROS + ["/usr/bin/python3", "-u", str(Path(__file__).resolve()), "--e4", "up"],
    "e4down": ROS + ["/usr/bin/python3", "-u", str(Path(__file__).resolve()), "--e4", "down"],
    "e4autoup": ROS + ["/usr/bin/python3", "-u", str(Path(__file__).resolve()), "--e4", "up", "--auto"],
    "e4autodown": ROS + ["/usr/bin/python3", "-u", str(Path(__file__).resolve()), "--e4", "down", "--auto"],
    "e4autoup-m4": ROS + ["/usr/bin/python3", "-u", str(Path(__file__).resolve()), "--e4", "up", "--auto", "--m4-slow"],
    "e4demo": ROS + ["/usr/bin/python3", "-u", str(Path(__file__).resolve()), "--e4", "up", "--demo"],
    "check": SLOW + ["--check"],
    "spin": SLOW,
    "stop": SLOW + ["--stop"],
}
RUN_DIR = Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp"))
LOCK = RUN_DIR / "crazyflie-run.lock"
LOG = RUN_DIR / "crazyflie-run.log"


def clean_env():
    """VS Code and conda add variables that can break ROS, so start from a short list."""
    keep = ("HOME", "USER", "LOGNAME", "LANG", "DISPLAY", "WAYLAND_DISPLAY",
            "XDG_RUNTIME_DIR", "DBUS_SESSION_BUS_ADDRESS")
    env = {k: os.environ[k] for k in keep if k in os.environ}
    return {**env, "HOME": str(HOME), "PATH": "/usr/local/bin:/usr/bin:/bin", "TERM": "xterm-256color"}


# ---------------------------------------------------------------- the radio
def radio_users():
    """(is a Crazyradio plugged in, names of the programs that have it open)."""
    nodes = set()
    for dev in Path("/sys/bus/usb/devices").glob("*"):
        try:
            if ((dev / "idVendor").read_text().strip(), (dev / "idProduct").read_text().strip()) == ("1915", "7777"):
                nodes.add("/dev/bus/usb/%03d/%03d" % (int((dev / "busnum").read_text()),
                                                      int((dev / "devnum").read_text())))
        except OSError:
            pass
    users = set()
    for fd in Path("/proc").glob("[0-9]*/fd/*"):
        try:
            if os.readlink(fd) in nodes:
                users.add((fd.parents[1] / "cmdline").read_bytes().replace(b"\0", b" ").decode()[:120])
        except OSError:
            pass
    return bool(nodes), sorted(users)


# ---------------------------------------------------------------- the window
def window(name):
    lock = open(LOCK, "a+")
    if not try_lock(lock):
        lock.seek(0)
        if name != "stop":
            print("An earlier test is still running, or is still switching the motors off.\n"
                  "Its last lines:\n" + tail(LOG) + "\nUse button 4 (STOP the motors) to end it.")
            return 1
        print("Stopping the earlier test first ...", flush=True)
        os.kill(int(lock.read()), signal.SIGTERM)
        while not try_lock(lock):
            time.sleep(0.2)
        print(tail(LOG))
    plugged, users = radio_users()
    if not plugged or users:
        print("The Crazyradio is not plugged in." if not plugged else
              "Another program is using the Crazyradio. Close it first:\n  " + "\n  ".join(users))
        if name != "stop":
            return 1
        print("Trying to stop the motors anyway ...", flush=True)

    ours, theirs = socket.socketpair()
    # The keeper inherits the lock and holds it until the script has really ended.
    keeper = subprocess.Popen(
        [sys.executable, os.path.abspath(__file__), "--keeper", name, str(theirs.fileno()), str(lock.fileno())],
        pass_fds=(theirs.fileno(), lock.fileno()), start_new_session=True, cwd=str(HOME),
        stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    theirs.close()
    lock.close()
    signal.signal(signal.SIGTSTP, signal.SIG_IGN)       # Ctrl+Z would freeze only this window
    signal.signal(signal.SIGINT, lambda *_: ours.send(b"\x03"))
    stdin = [sys.stdin.fileno()]
    while True:
        ready, _, _ = select.select([ours] + stdin, [], [])
        if ours in ready:
            try:
                data = ours.recv(4096)
            except ConnectionResetError:
                data = b""
            if not data:
                return keeper.wait()
            os.write(1, data)
        elif ready:
            data = os.read(stdin[0], 4096)
            if data:
                ours.send(data)
            else:
                stdin = []


def try_lock(lock):
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return True
    except BlockingIOError:
        return False


def tail(path, lines=8):
    try:
        text = Path(path).read_text(errors="replace")
    except OSError:
        return ""
    return "\n".join("  " + line for line in text.splitlines()[-lines:])


# ---------------------------------------------------------------- the keeper
class Keeper:
    again = False           # repeat the Ctrl+C until the script ends

    def __init__(self, sock):
        self.sock, self.stop_asked, self.typed, self.log = sock, False, b"", open(LOG, "wb", buffering=0)
        sock.setblocking(False)
        signal.signal(signal.SIGTERM, self._terminated)
        for sig in (signal.SIGHUP, signal.SIGINT):
            signal.signal(sig, signal.SIG_IGN)

    def _terminated(self, *_):
        self.stop_asked = True

    def show(self, data):
        """To the log, and to the window if it is there. Never wait for the window."""
        self.log.write(data)
        if self.sock:
            try:
                self.sock.send(data)
            except BlockingIOError:
                pass
            except OSError:
                self.lost()

    def lost(self):
        self.sock.close()
        self.sock, self.stop_asked = None, True

    def run(self, command):
        """Run one command on its own terminal. Returns (exit code, output)."""
        # The child must not inherit the ignored signals, or Ctrl+C would not reach it.
        pid, master = pty.fork()
        if pid == 0:
            for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
                signal.signal(sig, signal.SIG_DFL)
            mode = termios.tcgetattr(0)
            mode[3] &= ~termios.ECHO                    # the window already shows what is typed
            termios.tcsetattr(0, termios.TCSANOW, mode)
            os.execve(command[0], command, clean_env())
        output, interrupted, warned, since = b"", False, False, None
        while True:
            if self.stop_asked and not interrupted:
                interrupted, since = True, time.time()
                self.interrupt(pid)
            elif self.stop_asked and self.again and time.time() - since > 5:
                since = time.time()
                self.interrupt(pid)
            if since and not self.sock and not warned and time.time() - since > 10:
                warned = True
                notify("Drone test NOT stopped yet", "Stay clear of the propellers. Check that the "
                       "Crazyradio is plugged in. It keeps trying.", urgent=True)
            ready, _, _ = select.select([master] + ([self.sock] if self.sock else []), [], [], 0.2)
            if self.sock in ready:
                try:
                    data = self.sock.recv(4096)
                except BlockingIOError:
                    data = None
                except OSError:
                    data = b""
                if data == b"":
                    self.lost()
                elif data:
                    if b"\x03" in data:
                        self.interrupt(pid)
                    data = data.replace(b"\x03", b"")
                    self.typed += data
                    os.write(master, data)
            if master in ready:
                try:
                    data = os.read(master, 4096)
                except OSError:                         # the script has ended
                    break
                output += data
                self.show(data)
        os.close(master)
        return os.waitstatus_to_exitcode(os.waitpid(pid, 0)[1]), output

    @staticmethod
    def interrupt(pid):
        try:
            os.killpg(pid, signal.SIGINT)
        except ProcessLookupError:
            pass


def notify(title, text, urgent=False):
    try:
        subprocess.Popen(["notify-send", "-u", "critical" if urgent else "normal", title, text])
    except OSError:
        pass


def keeper(name, sock_fd, lock_fd):
    os.ftruncate(lock_fd, 0)
    os.write(lock_fd, str(os.getpid()).encode())
    os.set_inheritable(lock_fd, False)
    os.set_inheritable(sock_fd, False)
    keep = Keeper(socket.socket(fileno=sock_fd))
    keep.again = name in ("s1", "e4up", "e4down", "e4autoup", "e4autodown", "e4autoup-m4", "e4demo")      # they wait for typing between the runs
    code, output = keep.run(COMMANDS[name])
    if name == "spin" and b"SPIN" in keep.typed and b"STOPPED:" not in output and b"Cancelled" not in output:
        keep.show(b"\r\nThe script ended without confirming the stop. Switching the motors off ...\r\n")
        keep.stop_asked = False
        code, output = keep.run(COMMANDS["stop"])
    if not keep.sock and name in ("spin", "stop"):
        notify("Drone test ended", "Motors confirmed off." if b"STOPPED:" in output else "No motor was started.")
    return code


# ---------------------------------------------------------------- S1 with its server
def with_server(script, *args, report=False):
    """Start the server and run a script that turns motors. report: read the end of S1 test 4."""
    log = RUN_DIR / "crazyflie-server.log"
    # A handler, not "ignore": the script must still get its own Ctrl+C.
    signal.signal(signal.SIGINT, lambda *_: None)
    server, code = None, 1
    try:
        print("Starting the Crazyswarm2 server ...")
        with open(log, "wb") as out:
            # Its own session: Ctrl+C must reach only the script, which needs the server to stop the motors.
            server = subprocess.Popen(SERVER, stdin=subprocess.DEVNULL, stdout=out,
                                      stderr=subprocess.STDOUT, start_new_session=True)
        code = subprocess.Popen(["/usr/bin/python3", "-u", script, *args], cwd=EXPERIMENTS).wait()
    finally:
        if server and server.poll() is None:
            for sig in (signal.SIGINT, signal.SIGKILL):
                try:
                    os.killpg(server.pid, sig)
                    server.wait(8)
                    break
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    pass
    if code == 0 and report:
        try:
            input("\nPlug the Crazyradio in again, wait 3 s and press Enter. ")
        except EOFError:
            return 1
        print("What the drone recorded in test 4:")
        code = subprocess.call([SLOW[0], "-u", str(HOME / "crazyflie-e4-stop/guard_report.py")])
    return code


# ---------------------------------------------------------------- S0 with its server
def s0():
    """Start the Crazyswarm2 server, run s0_check.py, stop the server."""
    log = RUN_DIR / "crazyflie-server.log"
    server = check = None
    try:
        print("Starting the Crazyswarm2 server ...")
        with open(log, "wb") as out:
            server = subprocess.Popen(
                SERVER,
                stdin=subprocess.DEVNULL, stdout=out, stderr=subprocess.STDOUT)
        check = subprocess.Popen(["/usr/bin/python3", "-u", "s0_check.py"], cwd=EXPERIMENTS)
        end = time.time() + 60
        while check.poll() is None:
            text = log.read_text(errors="replace")
            if server.poll() is not None or "process has died" in text or time.time() > end:
                print("\nPROBLEM  The server did not reach the drone. Is the drone switched on? "
                      f"Server messages ({log}):\n{tail(log, 12)}")
                return 1
            time.sleep(0.2)
        print("\nS0 finished." if check.returncode == 0 else "\nS0 did not finish.")
        return check.returncode
    except KeyboardInterrupt:
        print("\nStopped.")
        return 130
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        for process in (check, server):
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                if process is None or process.poll() is not None:
                    break
                process.send_signal(sig)
                try:
                    process.wait(8)
                except subprocess.TimeoutExpired:
                    pass
        print("Server closed, the radio is free.")


if __name__ == "__main__":
    if sys.argv[1] == "--keeper":
        sys.exit(keeper(sys.argv[2], int(sys.argv[3]), int(sys.argv[4])))
    if sys.argv[1] == "--s1":
        sys.exit(with_server("s1_stop_test.py", report=True))
    if sys.argv[1] == "--compare":
        sys.exit(with_server("e4_motor_compare.py", "--config", "CFB-A"))
    if sys.argv[1] == "--e4":
        sys.exit(with_server("e4_thrust_map.py", "--config", "CFB-A", "--sweep", *sys.argv[2:]))
    sys.exit(s0() if sys.argv[1] == "--s0" else window(sys.argv[1]))
