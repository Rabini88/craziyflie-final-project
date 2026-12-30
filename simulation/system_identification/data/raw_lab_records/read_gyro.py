"""Read-only: scan, connect, log gyro + accel for N s. Sends no setpoints, arming or param writes."""
import sys, time, csv, statistics as st, os
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.syncLogger import SyncLogger
S = os.path.dirname(os.path.abspath(__file__))
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 5
cflib.crtp.init_drivers()
if len(sys.argv) > 1 and sys.argv[1] != 'scan':
    uri = sys.argv[1]
else:
    found = cflib.crtp.scan_interfaces(0xE7E7E7E7E7)
    print('scan:', found)
    if not found: sys.exit('no Crazyflie answered')
    uri = found[0][0]
cf = Crazyflie(rw_cache=os.path.join(S, 'cache'))
cf.commander.send_setpoint = lambda *a, **k: None  # close_link() would otherwise send a zero setpoint
names = ['gyro.x', 'gyro.y', 'gyro.z', 'acc.x', 'acc.y', 'acc.z']
lg = LogConfig('imu', 10)
for n in names: lg.add_variable(n, 'FP16')
rows = []
import threading
ready = threading.Event()
cf._log_toc_updated_cb = lambda *a: ready.set()   # stop setup here: skip memory + param download
cf.connection_failed.add_callback(lambda u, m: print('connection failed:', m))
cf.connection_lost.add_callback(lambda u, m: print('connection lost:', m))
for n in ('pm.vbat',): lg.add_variable(n, 'FP16')
names.append('pm.vbat')
cf.open_link(uri)
try:
    if not ready.wait(15): sys.exit('no log TOC after 15 s')
    print('connected', uri)
    lg.data_received_cb.add_callback(lambda ts, d, l: rows.append([ts] + [d[n] for n in names]))
    lg.error_cb.add_callback(lambda l, m: print('log error:', m))
    cf.log.add_config(lg); lg.start(); time.sleep(secs); lg.stop(); time.sleep(.3)
finally:
    cf.close_link()
if not rows: sys.exit('no samples')
with open(os.path.join(S, 'gyro.csv'), 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['t_ms'] + names); w.writerows(rows)
print(len(rows), 'samples')
for i, n in enumerate(names, 1):
    c = [r[i] for r in rows]
    print(f'{n}: mean {st.mean(c):.4f} sd {st.pstdev(c):.4f} min {min(c):.4f} max {max(c):.4f}')
