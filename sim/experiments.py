"""Run predefined sensitivity checks with 30 paired seeds. Standard library only.
Outputs stay under sim/build by default. Build the simulator first.
"""
from pathlib import Path
from statistics import mean, stdev
from math import sqrt
import csv
import subprocess
import io

base = Path(__file__).resolve().parent
folder = base / 'build' / 'sensitivity'
folder.mkdir(parents=True, exist_ok=True)
jar = base / 'build' / 'bob.jar'
if not jar.exists():
    raise SystemExit('Build first with bash sim/run.sh build or sim\\run.cmd build.')
baseline = ['C',1,31452,360,270,80,5,140,100,82,65,1,0]
cases = {
    'baseline': {},
    'blue': {1:-1},
    'half_turn': {3:180},
    'slow_turn': {4:90},
    'slow_camera': {5:160},
    'dropouts': {6:30},
    'slow_feed': {7:320},
    'tight_shots': {8:50},
    'loose_shots': {8:200},
    'weak_pickup': {9:45},
    'strict_gate': {10:85},
    'larger_drift': {11:3},
    'partner_20s': {12:20},
}
result=[]
for name, changes in cases.items():
    values=baseline.copy()
    for i,value in changes.items():
        values[i]=value
    text=subprocess.check_output(['java','-Xmx384m','-jar',str(jar),'batch','30',
                                  ','.join(map(str,values))],text=True,encoding='utf-8')
    (folder/(name+'.csv')).write_text(text,encoding='utf-8')
    data=list(csv.DictReader(io.StringIO(text)))
    assert len(data)==120
    for r in data:
        assert int(r['settled'])+int(r['missed'])+int(r['airborne'])==int(r['released'])
        assert 0<=4+int(r['collected'])-int(r['released'])<=4
    runs={(r['profile'],int(r['seed'])):int(r['settled']) for r in data}
    seeds=range(31452,31482)
    row=[name]
    for p in 'ABCD':
        row.append(round(mean(runs[p,s] for s in seeds),2))
    for early,late in [('A','B'),('B','C'),('C','D')]:
        delta=[runs[late,s]-runs[early,s] for s in seeds]
        row.extend([round(mean(delta),2),round(2.04523*stdev(delta)/sqrt(30),2)])
    result.append(row)
    print(name,row[1:5],flush=True)
with (folder/'summary.csv').open('w',encoding='utf-8',newline='') as f:
    writer=csv.writer(f)
    writer.writerow(['case','A','B','C','D','B-A','B-A_half95','C-B','C-B_half95','D-C','D-C_half95'])
    writer.writerows(result)
print('Saved',folder)
