#!/usr/bin/env python3
"""Tekrar kosularini birlestir: derinlige gore hata (kosu basina ortanca ve %95), kosular arasi en kucuk-en buyuk,
ayrica kapsama ve en derin capa. Kullanim: aggregate_depth.py "A:kosu1,kosu2" "B:kosu3,kosu4"  (evidence/10_uwb/ altinda)
"""
import csv
import json
import math
import os
import sys

import numpy as np

E = os.path.expanduser(os.environ.get('BIYOBOT_WS', '~/biyobot_ws') + '/evidence/10_uwb')
BINS = [(0, 1.5), (1.5, 3), (3, 4.5), (4.5, 6), (6, 8)]


def run_stats(run):
    out = f'{E}/{run}'
    gt = {}
    for r in csv.DictReader(open(f'{out}/track.csv')):
        gt.setdefault(r['ns'], []).append((float(r['t']), float(r['x']), float(r['y'])))
    gt = {k: np.array(v) for k, v in gt.items()}
    D, Er = [], []
    for r in csv.DictReader(open(f'{out}/central_track.csv')):
        G = gt.get(r['ns'])
        t = float(r['t'])
        k = int(np.argmin(abs(G[:, 0] - t)))
        if abs(G[k, 0] - t) > 0.3:
            continue
        D.append(math.hypot(G[k, 1], G[k, 2]))
        Er.append(math.hypot(float(r['ux']) - G[k, 1], float(r['uy']) - G[k, 2]))
    D, Er = np.array(D), np.array(Er)
    res = {}
    for a, b in BINS:
        m = (D >= a) & (D < b)
        res[(a, b)] = (np.median(Er[m]), np.percentile(Er[m], 95), int(m.sum())) if m.sum() >= 30 else None
    met = json.load(open(f'{out}/central_metrics.json'))
    h = met['harita']['LiDAR+gecilebilirlik+temas']
    allD = np.concatenate([np.hypot(G[:, 1], G[:, 2]) for G in gt.values()])
    return res, h['kapsama_serbest_alan_yuzde'], (met.get('kurbaga') or {}).get('en_uzak_capa_giristen_m'), allD.max(), \
        float(np.percentile(Er, 95))


def fmt(v):
    return f'{v * 100:.0f}' if v is not None else '-'


groups = []
for arg in sys.argv[1:]:
    name, runs = arg.split(':')
    runs = [r for r in runs.split(',') if os.path.exists(f'{E}/{r}/central_metrics.json')]
    groups.append((name, runs, [run_stats(r) for r in runs]))

print('Derinlige gore konum hatasi [cm]: kosu basina ortanca ve %95, "en kucuk-en buyuk (kosu sayisi)"\n')
print('| Girise uzaklik | ' + ' | '.join(f'{n}: ortanca | {n}: %95' for n, _, _ in groups) + ' |')
print('|---|' + '---|---|' * len(groups))
for b in BINS:
    row = [f'{b[0]}-{b[1]} m']
    for _, _, S in groups:
        v = [s[0][b] for s in S if s[0][b] is not None]
        if not v:
            row += ['-', '-']
            continue
        med, p95 = [x[0] for x in v], [x[1] for x in v]
        row.append(f'{fmt(min(med))}-{fmt(max(med))} ({len(v)})')
        row.append(f'{fmt(min(p95))}-{fmt(max(p95))} ({len(v)})')
    print('| ' + ' | '.join(row) + ' |')
print()
for n, runs, S in groups:
    print(f'{n}: kosular {runs}')
    print(f'   kapsama %: {[s[1] for s in S]} | en derin capa m: {[s[2] for s in S]} | en derin iz m: '
          f'{[round(s[3], 1) for s in S]} | genel %95 cm: {[round(s[4] * 100) for s in S]}')
