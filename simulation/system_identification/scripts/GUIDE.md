# System identification: simulation, lab scripts and analysis

This folder turns every experiment of [`../experiment_protocols.md`](../experiment_protocols.md) into three steps: rehearse it in PyBullet, run it on the drone through **Crazyswarm2**, and turn the recording into parameters.

> [!WARNING]
> The scripts were tested on the simulated drone, and partly on a real ROS 2 with a simulated drone behind it (section 6). They have **not** run on the real Crazyflie yet. Do `s0_check.py` and `s1_stop_test.py` first.

## 1. How it fits together

```mermaid
flowchart LR
    exp["experiments/<br/>lab scripts E1 to E10"]
    exp -->|"Crazyswarm2, radio"| drone["Real drone"]
    exp -->|"run_sim.py"| sim["PyBullet drone"]
    drone --> data["data/"]
    sim --> datasim["data_sim/"]
    data --> an["analysis/"]
    datasim --> an
    an --> params["params.json"]
    params -->|"--params"| sim
```

The simulation does not copy the experiments. It runs the **same lab script** and only replaces the drone behind it. So a rehearsal tests the script that will really run, and both kinds of files have the same format.

| Folder | What is in it | Where it runs |
| --- | --- | --- |
| `experiments/` | lab scripts and the Crazyswarm2 `config/*.yaml` files | Ubuntu with ROS 2 and Crazyswarm2 |
| `simulation/` | PyBullet drone, scale rig, pendulum, `run_sim.py` | any computer, also Windows |
| `analysis/` | recording → parameters, checks and plots | any computer, also Windows |

## 2. Install

### 2.1 Simulation and analysis (Windows is fine)

The environment needs conda. If you do not have it: `winget install CondaForge.Miniforge3`, then open **Miniforge Prompt**. Go to this folder and run:

```powershell
conda env create -f environment.yml
conda activate crazyflie-sysid
cd simulation
python -m pytest test_sim.py
```

Run `conda activate crazyflie-sysid` again in every new window. Conda keeps the environment outside Google Drive, so Drive does not sync thousands of files.

A plain `pip install pybullet` does not work well on Windows: there is no ready build, so it needs the Visual Studio compiler.

### 2.2 Crazyswarm2 (the lab computer)

Crazyswarm2 needs **Ubuntu 24.04 with ROS 2 Jazzy** (or 22.04 with Humble). Its developers call Windows with WSL experimental and advise against a virtual machine. Follow the [installation page](https://imrclab.github.io/crazyswarm2/installation.html), including the USB permissions for the Crazyradio. Clone our repository there too, in a path without spaces.

Then, once:

1. Update the drone firmware (section 2.3).
2. Put the radio address of the drone in `uri:` in the three files in `experiments/config/`.
3. For the arena: copy `motion_capture.yaml` from Crazyswarm2 next to them, and set `type`, `hostname` and the marker positions.

The lab scripts use the Python of ROS. They do not need the conda environment.

### 2.3 Drone firmware (once)

The drone needs firmware 2026.08 or later (protocol, section 3.3). Older versions do not log the motor speed, and the server will not start with our yaml files. The update is done with Bitcraze's program **cfclient**. These steps are for Windows.

1. **Install cfclient** in its own environment, outside Google Drive. If Python 3.12 is missing: `winget install Python.Python.3.12`, then open a new PowerShell.

```powershell
py -3.12 -m venv C:\venvs\crazyflie
C:\venvs\crazyflie\Scripts\python.exe -m pip install cfclient==2026.8.1
```

2. **Crazyradio 2.0 only, once:** hold its button while plugging it in, and copy the firmware `.uf2` file to the drive that appears ([Bitcraze tutorial](https://bitcraze.io/documentation/tutorials/getting-started-with-crazyradio-2-0)).
3. **Radio driver:** plug the Crazyradio in normally and run [Zadig](https://zadig.akeo.ie). Select **only** the Crazyradio, choose libusb-win32 and install. If it does not work, use libusbK.
4. **Update:** start `C:\venvs\crazyflie\Scripts\cfclient.exe`. Go to *Connect > Bootloader*, connect by radio, choose platform **cf21bl** and release 2026.08 or later, then *Program*. Keep the decks and a charged battery attached. Do not touch the drone until the status is idle.

Disconnect cfclient before you start Crazyswarm2. Only one program can use the radio link.

## 3. Rehearse in PyBullet

```powershell
cd simulation
python run_sim.py E5             # one experiment
python run_sim.py E8 --gui       # watch it, in real time
python run_sim.py all            # all nine, about 5 minutes
cd ..\analysis
python analyze_all.py --config SIM --sim
```

The last command compares every result with the true value that was put into the simulation. This shows that the script, the recording and the analysis work together.

What each simulation does:

| Experiment | In PyBullet |
| --- | --- |
| E1 | The drone stands with two feet on a scale and two on a block. The reading is the contact force. |
| E2 | No physics, only caliper readings with small errors. |
| E3 | The drone (and the reference rod) hangs on two threads and swings. |
| E4, E5 | The drone is upside down on a post on a scale. PWM and battery voltage give the motor speeds. |
| E6, E7, E8 | Free flight with the model of protocol section 2.3, including motor lag and drag. |
| E9 | Only sensor noise. The noise level is invented. |
| E10 | Only the Flow deck, held by hand at the heights of the labels. A rough flow model, only to check that the files are written. |

Default parameters come from the literature table of the protocol, and the center of mass is invented. After the lab, fly the simulation with our values:

```powershell
python run_sim.py E8 --config CFB-A --params ../../results/CFB-A/params.json
```

**Limits.** The flight controller is a simple one, not the firmware's PID. Ground effect, products of inertia and the airflow between rotors are missing. Real data will be less clean than the simulated data.

## 4. Run on the drone

No game controller is used. `teleop:=False` turns it off. "No joystick found" is a normal message.

**Terminal 1: the server.** Use the yaml file of the experiment. Write the full path.

```bash
source /opt/ros/jazzy/setup.bash        # and your workspace, if you built from source
ros2 launch crazyflie launch.py crazyflies_yaml_file:=$HOME/<repo>/simulation/system_identification/scripts/experiments/config/crazyflies_bench.yaml mocap:=False teleop:=False
```

**Terminal 2: the script**, in the `experiments/` folder, after the same `source` line.

| Order | Command (`python3 ...`) | Yaml file | Propellers |
| --- | --- | --- | --- |
| Check | `s0_check.py` (add `--flight` for the flight files) | any | any |
| Stop test, every day | `s1_stop_test.py` (PWM 7000, lowest speed) | bench | on, turning slowly |
| E1 | `e1_mass_cog.py --config CFB-A` | no drone | - |
| E2 | `e2_geometry.py --config CFB-A` | no drone | - |
| E3 | `e3_pendulum.py --config CFB-A --position rod`, then `A`, `B`, `C` | bench | on, not turning |
| E4 | `e4_thrust_map.py --config CFB-A --sweep up`, then `down`, `up`, `max` | bench | on |
| E5 | `e5_motor_step.py --config CFB-A --series 1`, then `2` | bench | on |
| E6 | `e6_yaw_flight.py --config CFB-A --flight 0 --angle 30`, then `--flight 1`, `2`, `3` | flow | on, flies |
| E7 | `e7_drag_flight.py --config CFB-A --axis x`, then `y`, `z` | arena | on, flies |
| E8 | `e8_validation.py --config CFB-A --test hover`, then `step_x`, `step_z`, `yaw`, then `estimation` twice (with `ros2 bag record /poses`) | arena (flow in the lab) | on, flies |
| E9 | `e9_imu_noise.py --config CFB-A --minutes 30` | bench | on, not turning |
| E10 | `e10_flow_deck.py --config CFB-A --part A` (lab day), `--part B` (with mocap and `ros2 bag record /poses`) | flow (A), arena (B) | on, not turning, held by hand |
| E11 | `e9_imu_noise.py --config CFB-A --name E11 --minutes 6` (with `ros2 bag record /poses`) | arena_still | on, not turning |

`CFB-A` is the configuration name of protocol section 3.2. For the arena file, replace `mocap:=False` with `motion_capture_yaml_file:=<full path>/motion_capture.yaml`.

### Stopping

| Situation | What happens |
| --- | --- |
| Ctrl+C in the **script** terminal, E4 or E5 | The script stops the motors and checks the logged PWM. |
| Ctrl+C in the script terminal, in flight | The drone lands. A second Ctrl+C cuts the motors and it falls. |
| Radio or server lost, E4 or E5 | The drone stops the motors by itself after 0.5 s (automatic stop in our firmware). **Not with the standard firmware.** |
| Radio or server lost, in flight | The drone keeps hovering until the battery is low. Be ready to catch it. |

Never close the server terminal while motors turn. In E4 and E5 the `/all/emergency` command does not help either (protocol, section 3.1).

The scripts also stop by themselves: battery below 3.3 V on the bench or 3.5 V in flight, a motor without speed for 1 s, no data for 0.5 s, or a drone that leaves its box.

### Recording

Every run writes to `../data/`:

- `<E>_<config>_<time>_<run>.json`: settings, typed-in values, and a `status`.
- `..._motors.csv` (PWM, RPM, battery), `..._imu.csv` (gyro, accelerometer), and in flight `..._att.csv` and `..._posvel.csv` (attitude, position and velocity estimate). 100 Hz, raw units in the column names, time from the drone's clock.
- E4 also writes `..._levels.csv`, one row per PWM level.

## 5. Analysis

```powershell
cd analysis
python analyze_e4.py --config CFB-A      # one experiment
python analyze_all.py --config CFB-A     # everything that was recorded
```

Results go to `../results/<config>/`: one `params.json` with every value, its 95 % interval and unit, and a plot per experiment. Follow the order E1, E2, E3, E4, E5, E6, E7, E8, because later ones use earlier results.

| Script | Uses | Gives |
| --- | --- | --- |
| `analyze_e1.py` | scale readings | `m`, `x_CoG`, `y_CoG` |
| `analyze_e2.py` | calipers | `L_a`, `ell`, `R_p` |
| `analyze_e3.py` | gyro, `m`, `x_CoG`, `s_x` | `I_xx`, `I_yy`, `I_zz`, `z_CoG`, rod check |
| `analyze_e4.py` | scale, RPM, voltage | `k_F`, `c_0`, `c_1`, `f_max` |
| `analyze_e5.py` | RPM steps, voltage, `c_0`, `c_1` | `tau_m` |
| `analyze_e6.py` | RPM, gyro, `I_zz` | `k_M`, `J_m` |
| `analyze_e7.py` | flight logs, `m`, `k_F` | `K_D_perp`, `K_D_par` |
| `analyze_e8.py` | flight logs, all parameters | prediction error of the model |
| `analyze_e9.py` | IMU at rest | noise, bias, Allan plot |

- `ok` and `WARN` lines are the checks of the protocol. A `WARN` means look, not delete.
- Only runs with `"status": "ok"` are used. To leave out a bad run, move its files to `../data/rejected/` and write down why (protocol, section 3.5). E1, E2, E9 and the rod use the newest run.
- E8 needs a good center of mass: an error of 0.02 mm already turns the prediction by about 4 deg/s after 0.2 s.

## 6. What was tested

| Test | Result |
| --- | --- |
| All nine experiments simulated and analysed, for two very different sets of parameters | every parameter within 1.1 % of the true value, except the center of mass: `x`, `y` within 0.03 mm, `z` within 0.3 mm |
| E5, E6 and E7 through the real `crazyflie_py` on ROS 2 Jazzy, with a simulated drone behind it | recorded and analysed correctly |
| Ctrl+C with turning motors, double Ctrl+C in flight, server killed, wrong yaml file | stopped, landed, or warned as in section 4 |
| Real radio, real firmware, real drone, Crazyswarm2's own server with our yaml files | **not tested** |

## 7. Differences from the protocol

- **E5:** the protocol fits a plain exponential. In the simulation this gave a time constant 8 % too short, because the battery voltage drops while the motors speed up. The analysis therefore includes the logged voltage (`tau_m`) and also saves the protocol's version (`tau_m_simple`). How large the effect is on our battery is not known yet.
- **E4:** from PWM 45000 up the motors rest after every level, not after three, to keep the 10 s limit of section 3.1.
- **E7:** a pass speeds up smoothly, keeps its speed and brakes. It is uploaded to the drone, because Crazyswarm2's `goTo` never flies at constant speed.
- **E8:** a "step" is a fast smooth move of 0.5 m in 1 s, because Crazyswarm2 commands no jumps in position this way.
- **E9:** only at rest. The part with turning motors is not included: 10 minutes of motors at hover breaks the 10 s limit of section 3.1.
- **E5 at 500 Hz** on a microSD card is not included.
- Crazyswarm2 allows 9 variables per log topic, so motors and gyro are separate topics. The analysis brings them to one time base.
