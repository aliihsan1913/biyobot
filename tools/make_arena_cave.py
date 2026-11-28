#!/usr/bin/env python3
"""Magara senaryosu: ayni arena, ama bocekler GIRISTEN (sol alt kose) baslar ve sabit UWB capalari yalniz giriste
(uwb.LAYOUTS['cave3']). Dunya ve gercek harita arena ile ayni; yalniz baslangic noktalari degisir
(WORLD=worlds/arena.world SPAWN=worlds/arena_cave.spawn ARENA=arena).
Baslangic noktalari giris bolgesinde (x, y < BOX) serbest, duvara >= 12 cm, birbirine >= 25 cm uzak secilir
(senaryo kurulumu; gercek harita burada sadece bocekleri duvarin icine koymamak icin kullanilir).
Kullanim: make_arena_cave.py [N=20] [BOX=2.0]
"""
import os
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt

W = os.path.expanduser(os.environ.get('BIYOBOT_WS', '~/biyobot_ws') + '/worlds')
n = int(sys.argv[1]) if len(sys.argv) > 1 else 20
BOX = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
RES, ORIG = 0.05, -0.10
gt = np.load(f'{W}/arena_gt.npy') == 1
clear = distance_transform_edt(~gt) * RES
rng = np.random.default_rng(7)
iy, ix = np.nonzero(clear >= 0.12)
X, Y = ORIG + (ix + 0.5) * RES, ORIG + (iy + 0.5) * RES
ok = (X > 0.1) & (Y > 0.1) & (X < BOX) & (Y < BOX)
X, Y = X[ok], Y[ok]
order = np.argsort(np.hypot(X, Y) + rng.uniform(0, 0.3, len(X)))   # koseye yakin olandan baslayarak
pts = []
for k in order:
    if all(np.hypot(X[k] - p[0], Y[k] - p[1]) >= 0.25 for p in pts):
        pts.append((X[k], Y[k], rng.uniform(-np.pi, np.pi)))
    if len(pts) == n:
        break
if len(pts) < n:
    sys.exit(f'HATA: giris bolgesine yalniz {len(pts)} nokta sigdi (BOX buyut)')
np.savetxt(f'{W}/arena_cave.spawn', np.array(pts), fmt='%.3f')   # dunya ayni: WORLD=arena.world SPAWN=bu dosya
P = np.array(pts)
print(f'{n} nokta, koseye uzaklik {np.hypot(P[:, 0], P[:, 1]).min():.2f} - {np.hypot(P[:, 0], P[:, 1]).max():.2f} m')
