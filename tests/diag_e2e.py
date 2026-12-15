#!/usr/bin/env python3
"""End-to-end: RoboSim's virtual Design 5L nodes (main 0x01 + head 0x02 behind the slip ring) answer PBDP over UDP,
and injected faults set the right fault codes.  make -C robosim diag-test"""
import struct, subprocess, sys, time
from pathlib import Path
HERE = Path(__file__).resolve().parent; ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE.parent / 'third_party' / 'pbdp' / 'diag'))
import pbdp

BIN = HERE.parent / 'build' / 'macosx' / 'arm64' / 'release' / 'robosim'; PORT = 47391
fails = []
def check(ok, what):
    print(('  ok   ' if ok else '  FAIL ') + what); (None if ok else fails.append(what))

app = subprocess.Popen([str(BIN), '--robot', 'robots/design5l', '--pbdp-port', str(PORT), '--screenshot', '/dev/null', '--frames', '100000'],
                       cwd=HERE.parent, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
try:
    time.sleep(6.0)                                                     # window + robot load + head spin-up
    c = pbdp.Client(pbdp.SimTransport(PORT), timeout=2.0)
    fault = lambda k, v: (c.t.s.sendto(f'fault {k} {v}'.encode(), c.t.addr), time.sleep(0.05))
    def wait_dtc(code, node=pbdp.MAIN, secs=6.0):
        t0 = time.time()
        while time.time() - t0 < secs:
            c.present(); st = dict(c.request_dtcs(node)).get(code, 0)
            if st & 1: return st
            time.sleep(0.25)
        return dict(c.request_dtcs(node)).get(code, 0)
    def request_dtcs(node):
        p = c.request(0x19, [2, 0xFF], dst=node); return [(int.from_bytes(p[i:i + 3], 'big'), p[i + 3]) for i in range(2, len(p), 4)]
    c.request_dtcs = request_dtcs

    idn = c.identify(); print('  main:', {k: idn[k] for k in ('part_number', 'hw_rev', 'reset_reason')})
    check(idn['part_number'] == 'KATI-D5L-MAIN' and idn['hw_rev'] == 5 and idn['dict_hash'] == int(pbdp.DICT['hash'], 16), 'identify main board (Design 5L, this dictionary)')
    c.dst = pbdp.HEAD; h = c.read('part_number', 'ccd_peak', 'ccd_dark_mean', 'laser_pulse', 'points_per_s', 'index_period'); c.dst = pbdp.MAIN
    print('  head (via the gateway):', h)
    check(h['part_number'] == 'KATI-D5L-HEAD' and h['points_per_s'] > 100, 'head board answers through the slip-ring gateway, LiDAR running')
    live = c.read('battery_voltage', 'head_rev_s', 'spin_duty', 'line_raw', 'colour_rgbc', 'camera_fps'); print('  live:', {k: v for k, v in live.items() if 'raw' not in k and 'rgbc' not in k})
    check(7.5 < live['battery_voltage'] < 8.1 and 2.5 < live['head_rev_s'] < 3.5 and live['camera_fps'] == 30, 'live data: battery, head spin, camera')
    d = request_dtcs(pbdp.MAIN) + request_dtcs(pbdp.HEAD)
    bad = [(pbdp.DTCS[k]['name'], pbdp.status_text(s)) for k, s in d if s & 1]
    check(bad == [('FLOOR_CAL_MISSING', pbdp.status_text(dict(d)[0x040003]))] or not bad, f'healthy robot: no failing codes except an uncalibrated floor ({bad})')

    c.session(3)
    # 1. dead left encoder + left wheel actuator test
    fault('enc_dead_l', 1); c.io(0x0302, b'\x00' + struct.pack('<h', 70))
    st = wait_dtc(0x020001); c.io_return(0x0302); fault('enc_dead_l', 0)
    fz = c.snapshot(0x020001); print('  ENCODER_MISMATCH_L:', pbdp.status_text(st), fz)
    check(st & 0x09 == 0x09 and fz.get('encoder_l') == 0, 'dead left encoder -> ENCODER_MISMATCH_L confirmed, freeze frame encoder_l 0 (the pivot meets the cell wall after ~1 s: a stall also fails this check, as on the robot)')
    # 2. physics fault: worn spin motor -> the head slows -> LIDAR_SPIN_UNDERSPEED
    fault('spin_weak', 1); st = wait_dtc(0x010001, secs=8); rps = c.read('head_rev_s')['head_rev_s']; fault('spin_weak', 0)
    print('  spin motor worn: head', rps, 'rev/s |', pbdp.status_text(st))
    check(st & 1 and rps < 2.4, 'worn spin motor slows the head in the physics -> LIDAR_SPIN_UNDERSPEED')
    # 3. laser open -> LASER_OPEN on the head board
    fault('laser_open', 1); st = wait_dtc(0x010005, node=pbdp.HEAD); fault('laser_open', 0)
    check(st & 1, f'laser open -> LASER_OPEN on the head board ({pbdp.status_text(st)})')
    # 4. battery low
    fault('battery_low', 1); st = wait_dtc(0x030001); v = c.read('battery_voltage')['battery_voltage']; fault('battery_low', 0)
    check(st & 1 and v < 6.8, f'battery low -> BATTERY_LOW ({v} V)')
    # 5. slip ring open: head unreachable (timeout), main logs HEAD_LINK_LOST
    fault('head_link_lost', 1); st = wait_dtc(0x050001)
    try: c.request(0x22, struct.pack('<H', 0x0200), dst=pbdp.HEAD); check(False, 'head unreachable with the slip ring open')
    except TimeoutError: check(st & 1, 'slip ring open -> head times out, HEAD_LINK_LOST on the main board')
    fault('head_link_lost', 0)
    # 6. routine on the head: CCD dark test
    c.dst = pbdp.HEAD; c.session(3); c.routine(0x0501, 1)
    for _ in range(20):
        time.sleep(0.2); p = c.routine(0x0501, 3)
        if p[3] == 2: break
    c.dst = pbdp.MAIN
    dark = struct.unpack_from('<HH', p, 4) if len(p) >= 8 else None; print('  ccd_dark_test (mean, mad x10):', dark)
    check(dark is not None and dark[0] > 0, 'head routine ccd_dark_test runs through the gateway')
    # 7. watchdog reset -> WATCHDOG_RESET, reset reason, memory kept
    c.t.s.sendto(b'reset 3', c.t.addr); time.sleep(0.3)
    idn = c.identify(); d = dict(request_dtcs(pbdp.MAIN))
    check(idn['reset_reason'] == 'watchdog' and d.get(0x070001, 0) & 1 and d.get(0x010001, 0) & 0x08, 'watchdog reset: reason, WATCHDOG_RESET, earlier codes kept (confirmed)')
    c.session(3); c.clear(); c.dst = pbdp.HEAD; c.session(3); c.clear(); c.dst = pbdp.MAIN
    left = [pbdp.DTCS[k]['name'] for k, s in request_dtcs(pbdp.MAIN) + request_dtcs(pbdp.HEAD) if s & 0x08 and k != 0x040003]
    check(not left, f'clear both nodes (FLOOR_CAL_MISSING comes back at once: no calibration run) {left}')
finally:
    app.terminate(); app.wait(5)
print('ROBOSIM DIAG END-TO-END ' + ('passed' if not fails else f'FAILED ({len(fails)})'))
sys.exit(1 if fails else 0)
