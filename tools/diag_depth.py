#!/usr/bin/env python3
"""Derinlige gore konum hatasi: bocegin girise (sol alt kose) gercek uzakligina gore hata ortancasi/%95, ve
o derinlikte gecen zaman. Kosular arasi adil karsilastirma icin (biri derine gidip digeri gitmediyse ortalama yaniltir).
Kullanim: diag_depth.py <kosu> [<kosu> ...]"""
import csv
import math
import sys

import numpy as np

BINS = [0, 1.5, 3, 4.5, 6, 8, 20]
import os  # noqa: E402
for out in sys.argv[1:]:
    if not os.path.exists(f'{out}/track.csv') or not os.path.exists(f'{out}/central_track.csv'):
        print(f'== {out}: kosu yok, atlandi (karsilastirma icin once o kosuyu uretin)')
        continue
    gt = {}
    for r in csv.DictReader(open(f'{out}/track.csv')):
        gt.setdefault(r['ns'], []).append((float(r['t']), float(r['x']), float(r['y'])))
    gt = {k: np.array(v) for k, v in gt.items()}
    D, E = [], []
    for r in csv.DictReader(open(f'{out}/central_track.csv')):
        G = gt.get(r['ns'])
        t = float(r['t'])
        k = int(np.argmin(abs(G[:, 0] - t)))
        if abs(G[k, 0] - t) > 0.3:
            continue
        D.append(math.hypot(G[k, 1], G[k, 2]))
        E.append(math.hypot(float(r['ux']) - G[k, 1], float(r['uy']) - G[k, 2]))
    D, E = np.array(D), np.array(E)
    allD = np.concatenate([np.hypot(G[:, 1], G[:, 2]) for G in gt.values()])
    print(f'== {out}  (gercek iz: en derin {allD.max():.1f} m, ortalama {allD.mean():.2f} m)')
    print('  derinlik [m]   zaman_%   hata_ortanca   hata_%95')
    for a, b in zip(BINS[:-1], BINS[1:]):
        m = (D >= a) & (D < b)
        tm = 100 * ((allD >= a) & (allD < b)).mean()
        if m.sum() < 20:
            print(f'  {a:4.1f}-{b:4.1f}      {tm:5.1f}        -')
            continue
        print(f'  {a:4.1f}-{b:4.1f}      {tm:5.1f}      {np.median(E[m]):6.3f}       {np.percentile(E[m], 95):6.3f}')
