import argparse
import csv
import math
from pathlib import Path
import statistics
import subprocess
import sys

p = argparse.ArgumentParser()
p.add_argument('--repeticoes', type=int, default=30)
a = p.parse_args()
if a.repeticoes < 1:
    p.error('repeticoes deve ser positivo')
Path('results').mkdir(exist_ok=True)
campos = ['cloud', 't1_ms', 't2_ms', 't3_ms', 'total_ms', 'deadline_ok']
registos = []
for r in range(1, a.repeticoes + 1):
    with open('results/benchmark_ultima_execucao.log', 'w') as log:
        subprocess.run(['./build/projeto'], stdout=log, check=True)
    with open('results/tempos.csv', newline='') as f:
        linhas = list(csv.DictReader(f))
    if [int(l['cloud']) for l in linhas] != [1, 2, 3]:
        raise ValueError('CSV incompleto')
    for l in linhas:
        ts = [float(l[k]) for k in campos[1:5]]
        if not all(math.isfinite(t) and t >= 0 for t in ts) or abs(sum(ts[:3])-ts[3]) > 1e-5:
            raise ValueError('Tempos inconsistentes')
        if int(l['deadline_ok']) != int(ts[3] < 95):
            raise ValueError('Estado da deadline inconsistente')
        registos.append({'repeticao': r, **l})
with open('results/benchmark.csv', 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=['repeticao', *campos]); w.writeheader(); w.writerows(registos)
resumo = []
for i in range(1,4):
    ls = [l for l in registos if int(l['cloud']) == i]
    row = {'cloud': i, 'repeticoes': len(ls)}
    for k in campos[1:5]:
        v = [float(l[k]) for l in ls]
        for nome, valor in [('min', min(v)), ('media', statistics.mean(v)), ('max', max(v))]:
            row[f'{k}_{nome}'] = f'{valor:.6f}'
    row['falhas'] = sum(int(l['deadline_ok']) == 0 for l in ls)
    resumo.append(row)
with open('results/resumo_tempos.csv', 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(resumo[0])); w.writeheader(); w.writerows(resumo)
print('Cloud | T1 media | T2 media | T3 media | Total min/media/max (ms) | Falhas')
for l in resumo:
    print(f"{l['cloud']:5} | {l['t1_ms_media']:>8} | {l['t2_ms_media']:>8} | {l['t3_ms_media']:>8} | "
          f"{l['total_ms_min']} / {l['total_ms_media']} / {l['total_ms_max']} | {l['falhas']}/{l['repeticoes']}")
falhas = sum(l['falhas'] for l in resumo)
print(f'{len(registos)-falhas}/{len(registos)} execucoes abaixo de 95 ms.')
print('Resultados em results/benchmark.csv e results/resumo_tempos.csv.')
print('Medicoes experimentais; nao constituem prova de WCET.')
sys.exit(1 if falhas else 0)
