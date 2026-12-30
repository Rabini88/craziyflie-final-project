# Other records from 29 and 30 December 2026

Not used for any result. The experiment data is one folder up.

| File | What |
| --- | --- |
| `gyro_first_read_20261229.csv`, `read_gyro.py` | First read of the sensors (8 s, drone at rest), and its script |
| `gyro_20261229_195100.csv`, `..._status.txt`, `log_gyro.py` | 75 s of gyro, accelerometer (g) and battery voltage, 100 Hz, started 19:51 |
| `Gyro-20261229T20-01-46.csv` | 7 s test recording with cfclient |
| `Gyro-20261229T21-42-51.csv` | 146 s, x, y and z gyro, 21:42 to 21:45, just before the first z recording of E3. Purpose not noted, not analysed |
| `Flow_motion-20261229T21-56-50.csv` | 4 s test of the Flow deck's motion counts |
| `cfclient_log_configs/` | The cfclient log settings. `Gyro.json` was changed several times during the evening, so go by the columns of each recording. This is its last version, z only |
| `drone_variable_lists/` | All log variables and parameters of the drone, for the standard 2026.08 firmware (`log589082286`, `params3421438279`) and ours (`log4286428164`, `params2422735176`) |
| `crazyswarm2_logs/` | Server log of every run on 30 December, below |

The ten E3 recordings are unchanged copies of the cfclient files. Two cfclient files with only a header line (21:56:59 and 21:57:18) were left out.

## Server logs

The last part of the file name is the start time in ms since 1970. "Rehearsal" means motor command 0, nothing turned.

| Start | Process number | Run |
| --- | --- | --- |
| 19:43, 19:46 | 22636, 23309 | Health check S0 and connection tests, no motors |
| 20:03 | 25389 | Rehearsal |
| 20:06 | 25717 | S1 stop test, PWM 7000 |
| 20:11 (two) | 26515, 26607 | Rehearsals |
| 20:13 | 26861 | `MotorCompare ... 201334-24` |
| 20:16, 20:17, 20:20 | 27281, 27437, 27984 | Rehearsals |
| 20:22 | 28269 | `E4 ... 202244-09_up`, M2 did not start |
| 20:29 | 29126 | `MotorCompare ... 202948-17` |
| 20:31 | 29243 | `E4 ... 203101-90_up` |
| 20:46 to 20:49 | 29985, 30488, 30642, 30768, 30898 | Rehearsals and tests, no motors |
| 20:52 | 31165 | `E4 ... 205202-91_down` |
| 21:06 | 31817 | `E4 ... 210652-25_up`, the data stopped |
| 21:09, 21:10 | 32660, 32784 | Data test and rehearsal, no motors |
| 21:11 | 32978 | `E4 ... 211152-47_up`, M4 slow |
| 21:15 | 33523 | Rehearsal |
| 21:17 | 33753 | `E4 ... 211735-31_up` |
