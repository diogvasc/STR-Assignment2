import argparse
import csv
import math
from pathlib import Path
import statistics
import subprocess
import sys

p = argparse.ArgumentParser()
p.add_argument('--repetitions', type=int, default=30)
a = p.parse_args()
if a.repetitions < 1:
    p.error('repetitions must be positive')
Path('results').mkdir(exist_ok=True)
fields = ['cloud', 't1_ms', 't2_ms', 't3_ms', 'total_ms', 'deadline_ok']
records = []
for r in range(1, a.repetitions + 1):
    with open('results/benchmark_last_run.log', 'w') as log:
        subprocess.run(['./build/project'], stdout=log, check=True)
    with open('results/times.csv', newline='') as f:
        rows = list(csv.DictReader(f))
    if [int(l['cloud']) for l in rows] != [1, 2, 3]:
        raise ValueError('incomplete CSV')
    for l in rows:
        ts = [float(l[k]) for k in fields[1:5]]
        if not all(math.isfinite(t) and t >= 0 for t in ts) or abs(sum(ts[:3])-ts[3]) > 1e-5:
            raise ValueError('inconsistent times')
        if int(l['deadline_ok']) != int(ts[3] < 95):
            raise ValueError('inconsistent deadline status')
        records.append({'run': r, **l})
with open('results/benchmark.csv', 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=['run', *fields]); w.writeheader(); w.writerows(records)
summary = []
for i in range(1,4):
    ls = [l for l in records if int(l['cloud']) == i]
    row = {'cloud': i, 'repetitions': len(ls)}
    for k in fields[1:5]:
        v = [float(l[k]) for l in ls]
        for name, value in [('min', min(v)), ('mean', statistics.mean(v)), ('max', max(v))]:
            row[f'{k}_{name}'] = f'{value:.6f}'
    row['failures'] = sum(int(l['deadline_ok']) == 0 for l in ls)
    summary.append(row)
with open('results/times_summary.csv', 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(summary[0])); w.writeheader(); w.writerows(summary)
print('Cloud | T1 mean | T2 mean | T3 mean | Total min/mean/max (ms) | Failures')
for l in summary:
    print(f"{l['cloud']:5} | {l['t1_ms_mean']:>8} | {l['t2_ms_mean']:>8} | {l['t3_ms_mean']:>8} | "
          f"{l['total_ms_min']} / {l['total_ms_mean']} / {l['total_ms_max']} | {l['failures']}/{l['repetitions']}")
failures = sum(l['failures'] for l in summary)
print(f'{len(records)-failures}/{len(records)} runs below 95 ms.')
print('Results in results/benchmark.csv and results/times_summary.csv.')
print('Experimental measurements; not a WCET proof.')
sys.exit(1 if failures else 0)
