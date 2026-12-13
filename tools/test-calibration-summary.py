#!/usr/bin/env python3
"""Replay two ideal spins, failed spins and incomplete calibration sessions."""
import math
from pathlib import Path
import runpy
import tempfile

analysis = runpy.run_path(str(Path(__file__).with_name("calibration-summary.py")))


def spin(sign, left_mm=10):
    for i in range(134):
        angle = sign * min(120, i) * 6
        c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        yield dict(trial=sign, t_s=i*.05, status='READY', x_mm=156, y_mm=-81,
                   forward_in=((-6)*(c-1)-left_mm*s)/25.4, left_in=(-6*s+left_mm*(c-1))/25.4,
                   turned_deg=angle, raw_x=angle*42, raw_y=angle*21,
                   stick_x=0, stick_y=0, turn=0 if i >= 120 else sign*.4)


def report(rows):
    return '\n'.join(analysis['odometry'](None, rows))


ccw, cw = list(spin(1)), list(spin(-1))
assert 'Try X **166 mm**, Y **-87 mm**' in report(ccw+cw)
assert 'opposite direction' in report(ccw)
assert 'Directions disagree' in report(ccw+list(spin(-1, 20)))
assert 'Turn twice' in report(ccw[:80])
assert 'no counts' in report([dict(r, raw_x=0) for r in ccw])
assert 'Finish was moving' in report(ccw[:121])
for i, change in [(4, dict(status='READ_ERROR')), (25, dict(t_s=1.8)),
                  (60, dict(forward_in=3)), (110, dict(left_in=float('nan')))]:
    trial = ccw.copy()
    trial[i] = dict(trial[i], **change)
    result = report(trial+cw)
    assert 'repeat.' in result and 'Try X' not in result, result

with tempfile.TemporaryDirectory() as temp:
    root = Path(temp)
    (root/'traces').mkdir()
    (root/'reports').mkdir()
    camera = root/'reports/camera-123.txt'
    camera.write_text('START camera=test\nINCOMPLETE FIT\nSTOP UP=false DOWN/blocked=false\n')
    (root/'traces/drainer-123.csv').write_text(
        'build,t_s,up,down,step,result,hub\nv85,1,0.1,0.8,0.01,450 mA,OK\n')
    practice = root/'traces/launcher-123.csv'
    practice.write_text('build,t_s,battery_v,feeding,result\nv86,0,12,false,START target=1040\n'
                        'v86,3,12,true,\nv86,5,11.9,false,VOLLEY n=1 dips=3\n')
    result = '\n'.join(analysis['summarize'](root))
    assert '11.9 V' in result and 'dips=3' in result and 'Release R1' not in result
    practice.write_text('build,t_s,battery_v,feeding,result\nv86,3,12,true,\n')
    assert 'Release R1' in '\n'.join(analysis['summarize'](root))
    assert 'Incomplete capture' in result and '450 mA' in result and 'Toggle down' in result
    camera.write_text('version=1 BLOCKED ONLY\nSTOP version=1 UP=true DOWN/blocked=true\n')
    assert 'blocking only' in '\n'.join(analysis['camera'](camera))
print('PASS calibration downloads: paired offsets, rejection, drainer and labeled camera')
