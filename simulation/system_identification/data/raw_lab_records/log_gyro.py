"""Log Crazyflie gyro/accel at 100 Hz until stopped (Ctrl+C or SIGTERM). Read-only:
no setpoints, arming or parameter writes. Each row reaches the disk as it arrives.
Reconnects by itself if the link drops. Usage: log_gyro.py [uri]"""
import csv, os, signal, sys, threading, time
from datetime import datetime
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
D = os.path.dirname(os.path.abspath(__file__))
URI = sys.argv[1] if len(sys.argv) > 1 else 'radio://0/80/2M/E7E7E7E7E7'
NAMES = ['gyro.x', 'gyro.y', 'gyro.z', 'acc.x', 'acc.y', 'acc.z', 'pm.vbat']
stop = threading.Event()
for s in (signal.SIGINT, signal.SIGTERM): signal.signal(s, lambda *a: stop.set())
def say(*a): print(datetime.now().strftime('%H:%M:%S'), *a, flush=True)
def wait(ev, secs):
    end = time.time() + secs
    while time.time() < end and not stop.is_set() and not ev.wait(.1): pass
    return ev.is_set()
path = os.path.join(D, datetime.now().strftime('gyro_%Y%m%d_%H%M%S.csv'))
f = open(path, 'w', newline='', buffering=1); w = csv.writer(f)
w.writerow(['pc_time_s', 'drone_ms'] + NAMES)
total = 0; last = 0.0; vbat = 0.0; lock = threading.Lock()
def on_data(ts, d, _):
    global total, last, vbat
    with lock:
        if f.closed: return
        w.writerow([f'{time.time():.3f}', ts] + [round(d[n], 5) for n in NAMES])
        total += 1; last = time.time(); vbat = d['pm.vbat']
def session():
    """One connection; returns when stopped or the link is lost."""
    global last
    cf = Crazyflie(rw_cache=os.path.join(D, '.cache'))
    cf.commander.send_setpoint = lambda *a, **k: None   # close_link() would send a zero setpoint
    toc, ptoc, lost, st = (threading.Event() for _ in range(4)); val = {}
    cf._log_toc_updated_cb = lambda *a: toc.set()       # skip memory download, not needed
    cf.connection_failed.add_callback(lambda u, m: lost.set())
    cf.connection_lost.add_callback(lambda u, m: lost.set())
    cf.console.receivedChar.add_callback(lambda t: (sys.stdout.write(t), sys.stdout.flush()))
    cf.open_link(URI)
    try:
        if not wait(toc, 8): return False
        say('connected')
        cf.param.refresh_toc(lambda *a: ptoc.set(), cf._toc_cache)
        if wait(ptoc, 15):
            cf.param.all_update_callback.add_callback(lambda n, v: (val.__setitem__(n, v), st.set()))
            cf.param.request_param_update('system.selftestPassed'); wait(st, 3)
        say('self-test:', {'1': 'passed', '0': 'FAILED'}.get(val.get('system.selftestPassed'), 'unknown'))
        lg = LogConfig('imu', 10)
        for n in NAMES: lg.add_variable(n, 'FP16')
        lg.data_received_cb.add_callback(on_data)
        lg.error_cb.add_callback(lambda l, m: say('log error:', m))
        cf.log.add_config(lg); lg.start(); last = time.time(); note = time.time() + 5; warned = False
        while not stop.is_set() and not lost.is_set():
            time.sleep(.2)
            if time.time() > note:
                say(f'{total} rows, battery {vbat:.2f} V, last row {time.time()-last:.1f} s ago'); note = time.time() + 60
                if 0 < vbat < 3.3 and not warned: say('BATTERY LOW, recharge the drone'); warned = True
            if time.time() - last > 60: say('no data for 60 s, reconnecting'); break
        if lost.is_set(): say('link lost')
        if stop.is_set(): lg.stop(); time.sleep(.2)
        return True
    finally:
        cf.close_link()
cflib.crtp.init_drivers(); say('saving to', path)
while not stop.is_set():
    try: ok = session()
    except Exception as e: ok = False; say('error:', repr(e))
    if not stop.is_set():
        if not ok: say('drone not answering, retrying')
        stop.wait(2)
with lock: f.close()
say(f'stopped, {total} rows saved in {path}')
