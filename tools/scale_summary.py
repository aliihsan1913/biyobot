#!/usr/bin/env python3
"""Olcekleme kosularinin ozet tablosu: acilis, spawn suresi, RTF, zirve RAM, hareketli bocek, sikisma.
Kullanim: scale_summary.py <cikti_klasoru> <kosu_klasoru> [...]
"""
import csv
import glob
import math
import os
import re
import sys

import numpy as np

out, runs = sys.argv[1], sys.argv[2:]
rows = []
for run in runs:
    r = {'kosu': os.path.basename(run)}
    m = re.search(r'(\d+)$', run)
    r['bocek'] = int(m.group(1)) if m else None
    spawn_t = []
    for p in glob.glob(f'{run}/spawn_*.log'):
        pass
    log = f'{os.path.dirname(run)}/log_{r["bocek"]}.out'
    if os.path.exists(log):
        txt = open(log).read()
        r['acilis'] = 'HATA' not in txt
        spawn_t = [int(x) for x in re.findall(r'\) +(\d+) sn', txt)]
        h = re.findall(r'HATA: (.*)', txt)
        r['hata'] = h[0][:80] if h else ''
    r['spawn_sn_ort/max'] = f'{np.mean(spawn_t):.1f}/{max(spawn_t)}' if spawn_t else '-'
    if os.path.exists(f'{run}/resources.txt'):
        rtf = [float(x) for x in re.findall(r'RTF=([\d.]+)', open(f'{run}/resources.txt').read())]
        r['RTF'] = round(float(np.mean(rtf)), 2) if rtf else None
    if os.path.exists(f'{run}/memory.txt'):
        mt = open(f'{run}/memory.txt').read()
        z = re.search(r'zirve_kullanim_MB=(\d+)', mt)
        r['zirve_RAM_MB'] = int(z.group(1)) if z else None
        r['RAM_siniri'] = 'RAM_SINIRI' in mt
    if os.path.exists(f'{run}/track.csv'):
        tr = {}
        for q in csv.DictReader(open(f'{run}/track.csv')):
            tr.setdefault(q['ns'], []).append((float(q['t']), float(q['x']), float(q['y'])))
        moving, dist, stuck = 0, [], []
        for ns, a in tr.items():
            a = np.array(a)
            d = float(np.hypot(np.diff(a[:, 1]), np.diff(a[:, 2])).sum())
            dist.append(d)
            k = np.searchsorted(a[:, 0], a[-1, 0] - 30)
            if np.hypot(np.diff(a[k:, 1]), np.diff(a[k:, 2])).sum() > 0.5:
                moving += 1
            # 10 sn pencerede 5 cm'den az net hareket -> sikisik
            t = a[:, 0]; j = 0; s = 0
            for i in range(len(t)):
                while t[i] - t[j] > 10:
                    j += 1
                if t[i] - t[j] > 9 and math.hypot(a[i, 1] - a[j, 1], a[i, 2] - a[j, 2]) < 0.05:
                    s += 1
            stuck.append(s / len(t))
        r['kayitli_bocek'] = len(tr)
        r['son30sn_hareketli'] = moving
        r['ort_yol_m'] = round(float(np.mean(dist)), 1) if dist else 0
        r['sikisik_zaman_yuzde'] = round(100 * float(np.mean(stuck)), 1) if stuck else 0
    rows.append(r)
keys = []
for r in rows:
    keys += [k for k in r if k not in keys]
md = '| ' + ' | '.join(keys) + ' |\n|' + '---|' * len(keys) + '\n'
md += ''.join('| ' + ' | '.join(str(r.get(k, '')) for k in keys) + ' |\n' for r in rows)
os.makedirs(out, exist_ok=True)
open(f'{out}/scale_summary.md', 'w').write(md)
print(md)
