#!/usr/bin/env python3
"""Bocek olcekli enkaz/magara test arenasi uretir (sabit tohum, tekrarlanabilir).

Ciktilar:
  worlds/arena.world         Gazebo Classic SDF
  worlds/arena.spawn         spawn noktalari (x y yaw), 50 adet
  worlds/arena_gt.npy/.yaml  ground-truth doluluk izgarasi (0.05 m), IoU icin
  evidence/02_arena/arena_top.png  olculu ustten gorunum
"""
import json
import math
import os
import random

import numpy as np

WS = os.path.expanduser(os.environ.get('BIYOBOT_WS', '~/biyobot_ws') + '')
SEED = 7
CELLS = 9          # 9x9 hucre
CELL = 0.65        # m -> arena 5.85 x 5.85 m
WALL_T = 0.05      # duvar kalinligi
WALL_H = 0.15      # LiDAR ~0.07 m'de, duvar onu kesin keser
LOOP_FRAC = 0.18   # ek kaldirilan duvar orani (dongu/magara hissi)
RES = 0.05

rng = random.Random(SEED)
W = CELLS * CELL

# --- 1) mukemmel labirent (DFS) -> cok sayida cikmaz sokak ---
# duvarlar: ('v', i, j) hucre (i,j) ile (i+1,j) arasi; ('h', i, j) (i,j) ile (i,j+1) arasi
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

# --- 2) oda (3x2 hucre acik alan) + rastgele donguler ---
for i in range(3, 6):
    for j in range(5, 7):
        walls.discard(('v', i, j)) if i < 5 else None
        walls.discard(('h', i, j)) if j < 6 else None
for w in sorted(walls):
    if rng.random() < LOOP_FRAC:
        walls.discard(w)

# --- 3) kutular (duvar + moloz) ---
boxes = []  # (cx, cy, sx, sy, yaw, h, isim)
for k, (o, i, j) in enumerate(sorted(walls)):
    if o == 'v':
        boxes.append(((i + 1) * CELL, (j + 0.5) * CELL, WALL_T, CELL + WALL_T, 0.0, WALL_H, f'w{k}'))
    else:
        boxes.append(((i + 0.5) * CELL, (j + 1) * CELL, CELL + WALL_T, WALL_T, 0.0, WALL_H, f'w{k}'))
for side, (cx, cy, sx, sy) in enumerate([(W / 2, 0, W + WALL_T, WALL_T), (W / 2, W, W + WALL_T, WALL_T),
                                         (0, W / 2, WALL_T, W + WALL_T), (W, W / 2, WALL_T, W + WALL_T)]):
    boxes.append((cx, cy, sx, sy, 0.0, WALL_H, f'outer{side}'))

# moloz: duvar dibine yaslanmis kucuk bloklar, gecidi 0.30-0.45 m'ye daraltir
spawn_cells = []
rubble_cells = set()
cells = [(i, j) for i in range(CELLS) for j in range(CELLS)]
rng.shuffle(cells)
for (i, j) in cells[:26]:
    rubble_cells.add((i, j))
    cx, cy = (i + 0.5) * CELL, (j + 0.5) * CELL
    side = rng.choice(['N', 'S', 'E', 'W'])
    depth = rng.uniform(0.08, 0.18)
    length = rng.uniform(0.08, 0.25)
    yaw = rng.uniform(-0.5, 0.5)
    h = rng.uniform(0.06, 0.15)
    off = CELL / 2 - WALL_T / 2 - depth / 2
    along = rng.uniform(-0.15, 0.15)
    if side == 'N':
        bx, by, sx, sy = cx + along, cy + off, length, depth
    elif side == 'S':
        bx, by, sx, sy = cx + along, cy - off, length, depth
    elif side == 'E':
        bx, by, sx, sy = cx + off, cy + along, depth, length
    else:
        bx, by, sx, sy = cx - off, cy + along, depth, length
    boxes.append((bx, by, sx, sy, yaw, h, f'rubble{i}_{j}'))

# --- 4) SDF yaz ---
def box_sdf(cx, cy, sx, sy, yaw, h, name, color):
    return f'''      <link name="{name}">
        <pose>{cx:.4f} {cy:.4f} {h / 2:.4f} 0 0 {yaw:.4f}</pose>
        <collision name="c"><geometry><box><size>{sx:.4f} {sy:.4f} {h:.4f}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx:.4f} {sy:.4f} {h:.4f}</size></box></geometry>
          <material><script><uri>file://media/materials/scripts/gazebo.material</uri><name>{color}</name></script></material></visual>
      </link>
'''

links = ''.join(box_sdf(*b, 'Gazebo/Grey' if b[6].startswith(('w', 'outer')) else 'Gazebo/Wood')
                for b in boxes)
sdf = f'''<?xml version="1.0"?>
<!-- tools/make_arena.py tarafindan uretildi (tohum {SEED}). Elle duzenleme; script'i calistir. -->
<sdf version="1.6">
  <world name="biyobot_arena">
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
os.makedirs(f'{WS}/worlds', exist_ok=True)
with open(f'{WS}/worlds/arena.world', 'w') as f:
    f.write(sdf)

# --- 5) ground-truth izgara ---
n = int(round(W / RES)) + 4          # 2 hucre pay
origin = -2 * RES
gt = np.zeros((n, n), dtype=np.uint8)  # 1 = dolu
ys, xs = np.mgrid[0:n, 0:n]
px = origin + (xs + 0.5) * RES
py = origin + (ys + 0.5) * RES
for (cx, cy, sx, sy, yaw, h, name) in boxes:
    c, s = math.cos(yaw), math.sin(yaw)
    lx = (px - cx) * c + (py - cy) * s
    ly = -(px - cx) * s + (py - cy) * c
    gt[(np.abs(lx) <= sx / 2) & (np.abs(ly) <= sy / 2)] = 1
inside = (px > 0) & (px < W) & (py > 0) & (py < W)
np.save(f'{WS}/worlds/arena_gt.npy', gt)
with open(f'{WS}/worlds/arena_gt.yaml', 'w') as f:
    f.write(f'resolution: {RES}\norigin: [{origin}, {origin}]\n'
            f'# gt[satir=y, sutun=x], 1 = dolu; arena ici: 0 < x,y < {W}\n')

# --- 6) spawn noktalari: molozsuz hucre merkezleri, dagitilmis ---
free = [c for c in [(i, j) for i in range(CELLS) for j in range(CELLS)] if c not in rubble_cells]
rng.shuffle(free)
free.sort(key=lambda c: 0 if c == (0, 0) else 1)  # biyobot_1 hep kose (0,0)
with open(f'{WS}/worlds/arena.spawn', 'w') as f:
    f.write('# x y yaw  (molozsuz hucre merkezleri)\n')
    for (i, j) in free[:50]:
        f.write(f'{(i + 0.5) * CELL:.3f} {(j + 0.5) * CELL:.3f} {rng.uniform(-math.pi, math.pi):.3f}\n')

# --- 7) olculu ustten gorunum ---
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

os.makedirs(f'{WS}/evidence/02_arena', exist_ok=True)
fig, ax = plt.subplots(figsize=(8, 8), dpi=130)
for (cx, cy, sx, sy, yaw, h, name) in boxes:
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(cx + dx * c - dy * s, cy + dx * s + dy * c)
           for dx, dy in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]
    ax.add_patch(Polygon(pts, closed=True,
                         color='#444' if name.startswith(('w', 'outer')) else '#b5651d'))
spawn = np.loadtxt(f'{WS}/worlds/arena.spawn')
ax.plot(spawn[:10, 0], spawn[:10, 1], 'o', color='tab:red', ms=4, label='spawn 1-10')
ax.plot(spawn[10:, 0], spawn[10:, 1], 'o', color='tab:red', ms=2, alpha=0.4, label='spawn 11-50')
ax.plot([0.2, 1.2], [-0.25, -0.25], 'k-', lw=2)
ax.text(0.7, -0.38, '1 m', ha='center')
ax.set_xlim(-0.5, W + 0.3); ax.set_ylim(-0.5, W + 0.3)
ax.set_aspect('equal'); ax.grid(alpha=0.2)
ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
ax.set_title(f'Biyobot test arenasi  {W:.2f} x {W:.2f} m  |  koridor {CELL - WALL_T:.2f} m, '
             f'molozlu gecit ~0.30-0.45 m\nduvar {WALL_H * 100:.0f} cm, gri = duvar, kahve = moloz '
             f'({len(rubble_cells)} blok), bocek ~0.10 x 0.13 m')
ax.legend(loc='upper right', fontsize=8)
fig.tight_layout()
fig.savefig(f'{WS}/evidence/02_arena/arena_top.png')

stats = dict(size_m=W, cells=CELLS, cell_m=CELL, corridor_m=round(CELL - WALL_T, 3),
             walls=sum(1 for b in boxes if b[6].startswith('w')), rubble=len(rubble_cells),
             occupied_frac_inside=round(float(gt[inside].mean()), 3), seed=SEED)
with open(f'{WS}/evidence/02_arena/arena_stats.json', 'w') as f:
    json.dump(stats, f, indent=2)
print(json.dumps(stats))
