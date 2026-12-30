# Automatic motor stop for the thrust rig (E4, E5)

Our change to the Crazyflie firmware. In the direct motor mode (`motorPowerSet.enable` not 0) the drone switches the motors off by itself when

1. the parameter `motorGuard.hb` has not changed for 0.5 s (radio, server or script lost),
2. one run lasts longer than 30 s, or
3. the command is above PWM 56000 for more than 4 s in one run.

The log variables `motorGuard.trip`, `runMs` and `spinDownMs` tell how the last run ended. Normal flight is not changed. A failed motor controller is not covered.

| File | What |
| --- | --- |
| `motor_guard.patch` | The change, for [bitcraze/crazyflie-firmware](https://github.com/bitcraze/crazyflie-firmware), tag `2026.08` (commit 54f31e2) |
| `cf21bl-e4-stop.bin` | The built firmware that is on the drone. **Only for the Crazyflie 2.1 Brushless** |
| `build.config` | The build settings (the default `cf21bl_defconfig`) |
| `test_guard.c` | Test of the logic on a computer |
| `slow_spin.py` | 3 s motor check at PWM 7000. `--check` turns nothing, `--stop` switches the motors off |
| `guard_report.py` | Reads from the drone how the last run ended |

SHA-256 of the built file: `0f4d22650ec9e3dfefe988d496e24e1f574c893d9072c263c291e252d551211c`

The two Python scripts use `cflib`. They and the Run buttons expect this folder's files in `~/crazyflie-e4-stop`, and `slow_spin.py` has the lab computer's cache path in it (`rw_cache`).

## Build

With Arm GNU Toolchain 13.3.rel1 (`arm-none-eabi`) on the `PATH`:

```bash
git clone --branch 2026.08 --recursive https://github.com/bitcraze/crazyflie-firmware.git
cd crazyflie-firmware
git apply <this folder>/motor_guard.patch
gcc -I src/drivers/interface <this folder>/test_guard.c -o test_guard && ./test_guard
make cf21bl_defconfig
make -j8        # gives build/cf21bl.bin
```

These steps (starting from the lab's copy of the same commit) gave exactly the file above, byte for byte.

## Flash

Charged battery, drone on and lying still, `cfclient` closed, everyone clear of the propellers:

```bash
cfloader flash cf21bl-e4-stop.bin stm32-fw -w radio://0/80/2M/E7E7E7E7E7
```

Then run the stop test (`../scripts/experiments/s1_stop_test.py`) before anything else that turns motors. To go back to the standard firmware, see section 5 of [`LAB_SUMMARY.md`](../../../LAB_SUMMARY.md).

The firmware is Bitcraze's and licensed under GPL-3.0, and so is this change to it. The source is the tag above plus the patch.
