#!/usr/bin/env python3
"""BUYUK magara dunyasi: kurbaga sicramasinin asil testi icin. Sabit UWB capalari yalniz girista (sol alt kose,
uwb.LAYOUTS['cave3']); derinde giris capalarina gorus yok (duvar arkasi > 4 duvar -> sinyal yok).

Ayni labirent ureteci (tools/make_arena.py) daha buyuk izgarada: 18x18 hucre x 0.65 m = 11.7 x 11.7 m (arena 5.85 m'nin
4 kati alan), az dongu (agac gibi dallanan tunel), ~%30 hucrede moloz. Bocekler giris bolgesinden baslar.

Ciktilar: worlds/bigcave.world, bigcave.spawn (giris kumesi), bigcave_gt.npy/.yaml (arena_w satiri ile),
          evidence/10_uwb/bigcave_top.png
Kullanim: make_bigcave.py [N_bocek=20]
"""
import math
import os
import random
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt

WS = os.path.expanduser(os.environ.get('BIYOBOT_WS', '~/biyobot_ws') + '')
SEED = 11
CELLS = 18
CELL = 0.65
WALL_T = 0.05
WALL_H = 0.15
LOOP_FRAC = 0.06
RUBBLE_FRAC = 0.30
RES = 0.05
NB = int(sys.argv[1]) if len(sys.argv) > 1 else 20

rng = random.Random(SEED)
W = CELLS * CELL

walls = set()
for i in range(CELLS):
    for j in range(CELLS):
        if i < CELLS - 1:
            walls.add(('v', i, j))
        if j < CELLS - 1:
            walls.add(('h', i, j))
seen = {(0, 0)}
stack = [(0, 0)]
while stack:
    i, j = stack[-1]
    nb = [(i + di, j + dj) for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1))
          if 0 <= i + di < CELLS and 0 <= j + dj < CELLS and (i + di, j + dj) not in seen]
    if not nb:
        stack.pop()
        continue
    ni, nj = rng.choice(nb)
    if ni != i:
        walls.discard(('v', min(i, ni), j))
    else:
        walls.discard(('h', i, min(j, nj)))
    seen.add((ni, nj))
    stack.append((ni, nj))
# giris odasi (ROOMxROOM hucre acik): bocekler burada baslar
ROOM = 3
for i in range(ROOM):
    for j in range(ROOM):
        if i < ROOM - 1:
            walls.discard(('v', i, j))
        if j < ROOM - 1:
            walls.discard(('h', i, j))
for w in sorted(walls):
    if rng.random() < LOOP_FRAC:
        walls.discard(w)

boxes = []
for k, (o, i, j) in enumerate(sorted(walls)):
    if o == 'v':
        boxes.append(((i + 1) * CELL, (j + 0.5) * CELL, WALL_T, CELL + WALL_T, 0.0, WALL_H, f'w{k}'))
    else:
        boxes.append(((i + 0.5) * CELL, (j + 1) * CELL, CELL + WALL_T, WALL_T, 0.0, WALL_H, f'w{k}'))
for side, (cx, cy, sx, sy) in enumerate([(W / 2, 0, W + WALL_T, WALL_T), (W / 2, W, W + WALL_T, WALL_T),
                                         (0, W / 2, WALL_T, W + WALL_T), (W, W / 2, WALL_T, W + WALL_T)]):
    boxes.append((cx, cy, sx, sy, 0.0, WALL_H, f'outer{side}'))
cells = [(i, j) for i in range(CELLS) for j in range(CELLS) if not (i < ROOM and j < ROOM)]
rng.shuffle(cells)
nr = int(RUBBLE_FRAC * len(cells))
for (i, j) in cells[:nr]:
    cx, cy = (i + 0.5) * CELL, (j + 0.5) * CELL
    side = rng.choice(['N', 'S', 'E', 'W'])
    depth, length = rng.uniform(0.08, 0.18), rng.uniform(0.08, 0.25)
    yaw, h = rng.uniform(-0.5, 0.5), rng.uniform(0.06, 0.15)
    off = CELL / 2 - WALL_T / 2 - depth / 2
    along = rng.uniform(-0.15, 0.15)
    bx, by, sx, sy = {'N': (cx + along, cy + off, length, depth), 'S': (cx + along, cy - off, length, depth),
                      'E': (cx + off, cy + along, depth, length), 'W': (cx - off, cy + along, depth, length)}[side]
    boxes.append((bx, by, sx, sy, yaw, h, f'rubble{i}_{j}'))


def box_sdf(cx, cy, sx, sy, yaw, h, name, color):
    return f'''      <link name="{name}">
        <pose>{cx:.4f} {cy:.4f} {h / 2:.4f} 0 0 {yaw:.4f}</pose>
        <collision name="c"><geometry><box><size>{sx:.4f} {sy:.4f} {h:.4f}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx:.4f} {sy:.4f} {h:.4f}</size></box></geometry>
          <material><script><uri>file://media/materials/scripts/gazebo.material</uri><name>{color}</name></script></material></visual>
      </link>
'''


links = ''.join(box_sdf(*b, 'Gazebo/Grey' if b[6].startswith(('w', 'outer')) else 'Gazebo/Wood') for b in boxes)
sdf = f'''<?xml version="1.0"?>
<!-- tools/make_bigcave.py tarafindan uretildi (tohum {SEED}). Elle duzenleme; script'i calistir. -->
<sdf version="1.6">
  <world name="biyobot_bigcave">
    <physics type="ode">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>500</real_time_update_rate>
    </physics>
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
    <model name="arena">
      <static>true</static>
{links}    </model>
  </world>
</sdf>
'''
with open(f'{WS}/worlds/bigcave.world', 'w') as f:
    f.write(sdf)

n = int(round(W / RES)) + 4
origin = -2 * RES
gt = np.zeros((n, n), dtype=np.uint8)
ys, xs = np.mgrid[0:n, 0:n]
px, py = origin + (xs + 0.5) * RES, origin + (ys + 0.5) * RES
for (cx, cy, sx, sy, yaw, h, name) in boxes:
    c, s = math.cos(yaw), math.sin(yaw)
    lx = (px - cx) * c + (py - cy) * s
    ly = -(px - cx) * s + (py - cy) * c
    gt[(np.abs(lx) <= sx / 2) & (np.abs(ly) <= sy / 2)] = 1
np.save(f'{WS}/worlds/bigcave_gt.npy', gt)
with open(f'{WS}/worlds/bigcave_gt.yaml', 'w') as f:
    f.write(f'resolution: {RES}\norigin: [{origin}, {origin}]\narena_w: {W}\n'
            f'# gt[satir=y, sutun=x], 1 = dolu; arena ici: 0 < x,y < {W}\n')

# giris kumesi: giris odasinda (x, y < 1.3) duvara >= 12 cm, birbirine >= 22 cm
clear = distance_transform_edt(gt == 0) * RES
iy, ix = np.nonzero(clear >= 0.12)
X, Y = origin + (ix + 0.5) * RES, origin + (iy + 0.5) * RES
ok = (X > 0.1) & (Y > 0.1) & (X < ROOM * CELL - 0.05) & (Y < ROOM * CELL - 0.05)
X, Y = X[ok], Y[ok]
order = list(range(len(X)))
rng.shuffle(order)
pts = []
for k in order:
    if all(math.hypot(X[k] - p[0], Y[k] - p[1]) >= 0.22 for p in pts):
        pts.append((X[k], Y[k], rng.uniform(-math.pi, math.pi)))
    if len(pts) == NB:
        break
if len(pts) < NB:
    sys.exit(f'HATA: giris odasina yalniz {len(pts)} bocek sigdi')
np.savetxt(f'{WS}/worlds/bigcave.spawn', np.array(pts), fmt='%.3f')

# yol uzunlugu (giristen labirent icinde en uzak hucre) -> rapor
from collections import deque  # noqa: E402
dist = {(0, 0): 0}
q = deque([(0, 0)])
while q:
    i, j = q.popleft()
    for di, dj, o, wi, wj in ((1, 0, 'v', i, j), (-1, 0, 'v', i - 1, j), (0, 1, 'h', i, j), (0, -1, 'h', i, j - 1)):
        a, b = i + di, j + dj
        if 0 <= a < CELLS and 0 <= b < CELLS and (a, b) not in dist and (o, wi, wj) not in walls:
            dist[(a, b)] = dist[(i, j)] + 1
            q.append((a, b))

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402
os.makedirs(f'{WS}/evidence/10_uwb', exist_ok=True)
fig, ax = plt.subplots(figsize=(9, 9), dpi=110)
for (cx, cy, sx, sy, yaw, h, name) in boxes:
    c, s = math.cos(yaw), math.sin(yaw)
    P = [(cx + dx * c - dy * s, cy + dx * s + dy * c)
         for dx, dy in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]
    ax.add_patch(Polygon(P, closed=True, color='#444' if name.startswith(('w', 'outer')) else '#b5651d'))
S = np.array(pts)
ax.plot(S[:, 0], S[:, 1], 'o', color='tab:red', ms=3, label=f'{NB} bocek (giris)')
ax.plot([-0.05, 1.30, -0.05], [-0.05, -0.05, 1.30], 'b^', ms=10, label='sabit UWB capasi (giris)')
ax.set_xlim(-0.3, W + 0.3); ax.set_ylim(-0.3, W + 0.3); ax.set_aspect('equal'); ax.legend(loc='upper right')
ax.set_title(f'Buyuk magara {W:.1f} x {W:.1f} m, {CELLS}x{CELLS} hucre, koridor {CELL - WALL_T:.2f} m\n'
             f'giristen en uzak hucre {max(dist.values())} hucre ({max(dist.values()) * CELL:.1f} m tunel yolu), '
             f'{nr} moloz')
fig.tight_layout(); fig.savefig(f'{WS}/evidence/10_uwb/bigcave_top.png')
print(f'boyut {W:.2f} m, izgara {n}x{n}, duvar {sum(1 for b in boxes if b[6].startswith("w"))}, moloz {nr}, '
      f'en uzak hucre {max(dist.values())} ({max(dist.values()) * CELL:.1f} m yol), {NB} bocek spawn')
