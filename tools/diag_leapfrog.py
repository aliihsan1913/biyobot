#!/usr/bin/env python3
"""Kurbaga sicramasi tanisi: robot bazinda hata (ortanca / en kotu), capa olarak gecen sure ve capa iken hata;
sabit capaya (giris) kac olcum dustugu. Kullanim: diag_leapfrog.py <kosu_klasoru>"""
import csv
import math
import os
import sys

import numpy as np

out = sys.argv[1]
gt = {}
for r in csv.DictReader(open(f'{out}/track.csv')):
    gt.setdefault(r['ns'], []).append((float(r['t']), float(r['x']), float(r['y'])))
gt = {k: np.array(v) for k, v in gt.items()}
roles = []
if os.path.exists(f'{out}/central_roles.csv'):
    roles = list(csv.DictReader(open(f'{out}/central_roles.csv')))


def role_at(ns, t):
    r = 'kasif'
    for x in roles:
        if x['ns'] == ns and float(x['t']) <= t:
            r = x['rol']
    return r


per = {}
for r in csv.DictReader(open(f'{out}/central_track.csv')):
    G = gt.get(r['ns'])
    t = float(r['t'])
    k = int(np.argmin(abs(G[:, 0] - t)))
    if abs(G[k, 0] - t) > 0.3:
        continue
    e = math.hypot(float(r['ux']) - G[k, 1], float(r['uy']) - G[k, 2])
    per.setdefault(r['ns'], []).append((t, e, float(r['sig_pos']), role_at(r['ns'], t), math.hypot(G[k, 1], G[k, 2])))
print('robot       ortanca  en_kotu  (t)    capa_iken_ortanca  capa_sure_%  hata>0.5m_%  tahmini_sigma_ortanca  girise_uzaklik_ort')
for ns in sorted(per, key=lambda s: int(s.split('_')[1])):
    A = per[ns]
    e = np.array([a[1] for a in A])
    cap = np.array([a[3] == 'capa' for a in A])
    w = int(np.argmax(e))
    print(f'{ns:11s} {np.median(e):6.3f}  {e.max():6.2f}  ({A[w][0]:5.0f})  '
          f'{(np.median(e[cap]) if cap.any() else float("nan")):8.3f}           {100 * cap.mean():5.1f}       '
          f'{100 * (e > 0.5).mean():5.1f}        {np.median([a[2] for a in A]):.3f}          {np.mean([a[4] for a in A]):.2f}')
