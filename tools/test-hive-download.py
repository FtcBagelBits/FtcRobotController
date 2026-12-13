#!/usr/bin/env python3
"""Exercise downloader success, optional failures, offline state and no-overwrite with fake adb."""
import os
from pathlib import Path
import subprocess
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parent.parent
FAKE = '''#!/usr/bin/env python3
import os, sys
from pathlib import Path
a=sys.argv[1:]
if a[0] in ('devices', 'disconnect', 'kill-server', 'start-server'): sys.exit(0)
if a[0]=='connect': print('connected'); sys.exit(0)
if a[0]=='-s': a=a[2:]
if a[0]=='get-state':
 print('offline' if os.environ.get('TEST_OFFLINE') else 'device'); sys.exit(0)
if a[:2]==['pull','/sdcard/FIRST/pollen-hive']:
 p=Path(a[2]); (p/'traces').mkdir(parents=True); (p/'reports').mkdir()
 (p/'teleop').mkdir()
 (p/'teleop'/'teleop-test.csv').write_text('t_s,kind,note\\n1,AIM,SHOT_START n=1\\n2,AIM,SHOT_CANCEL n=1 phase=AIMING reason=driver_turned\\n')
 (p/'camera.properties').write_text('pipeline=4\\n')
 (p/'reports'/'match.txt').write_text('START build=pollen-hive-v7\\n')
 (p/'traces'/'odometry-123.csv').write_text('build,trial,status\\nv85,1,READ_ERROR\\n')
 (p/'traces'/'match.txt.csv').write_text('t_s,phase,kind,reason,decision_inputs,decision_launcher_tps\\n1,COAST,SAMPLE,waiting,evaluated=COAST coast_speed_ok=false,101\\n2,PARK,TRANSITION,flywheel did not stop,evaluated=COAST coast_speed_ok=false,101\\n')
 sys.exit(0)
if a[0]=='shell' and a[1]=='ls /sdcard': print('robotControllerLog.txt'); sys.exit(0)
if a[0]=='shell' and a[1]=='ls /sdcard/FIRST': print('robot.xml'); sys.exit(0)
if a[:2]==['pull','/sdcard/robotControllerLog.txt'] or a[:2]==['pull','/sdcard/FIRST/robot.xml']:
 (Path(a[2])/Path(a[1]).name).write_text('fixture'); sys.exit(0)
if a[0]=='shell': print('fixture status'); sys.exit(0)
if a[0]=='logcat': print('fixture logcat'); sys.exit(0)
sys.exit(1)
'''

with tempfile.TemporaryDirectory() as tmp:
    folder = Path(tmp)
    adb = folder / 'adb'
    adb.write_text(FAKE)
    adb.chmod(0o755)
    env = dict(os.environ, PATH=str(folder) + os.pathsep + os.environ['PATH'],
               FTC_ADB=str(adb), FTC_ROBOT_SERIAL='192.168.43.1:5555', FTC_ADB_TIMEOUT='5')
    output = folder / 'session'
    cmd = ['bash', str(ROOT / 'tools/hive-benchmark-download.sh'), str(output)]
    result = subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr + result.stdout
    with zipfile.ZipFile(str(output) + '.zip') as z:
        for name in ['calibration-summary.md', 'pollen-hive/traces/match.txt.csv', 'pollen-hive/camera.properties',
                     'robot-logs/robotControllerLog.txt', 'configs/robot.xml', 'storage.txt', 'logcat.txt']:
            assert 'session/' + name in z.namelist(), name
        assert 'driver_turned' in z.read('session/shots/circle-attempts.csv').decode()
        assert '1 canceled' in z.read('session/shot-summary.md').decode()
        assert 'not READY' in z.read('session/calibration-summary.md').decode()
    assert 'odometry-123' not in (output / 'auto-summary.md').read_text()
    assert '101.0' in (output / 'auto-summary.md').read_text()
    assert 'flywheel did not stop' in (output / 'auto-summary.md').read_text()
    assert subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True).returncode != 0
    offline = folder / 'offline'
    result = subprocess.run(cmd[:-1] + [str(offline)], cwd=ROOT,
                            env=dict(env, TEST_OFFLINE='1'), capture_output=True, text=True)
    assert result.returncode != 0 and 'not online' in result.stderr
    assert not offline.exists()
    # Relative output paths must still refer to the caller's directory; collecting
    # checkout metadata must not cd the rest of the download into the repository.
    result = subprocess.run(cmd[:-1] + ['outside-session'], cwd=folder, env=env,
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stderr + result.stdout
    assert (folder / 'outside-session.zip').exists()
    assert ('Checkout: ' + str(ROOT)) in (folder / 'outside-session/checkout.txt').read_text()
print('PASS hive download: raw files, optional failures, summary, no-overwrite and offline handling')
