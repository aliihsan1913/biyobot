#!/usr/bin/env python3
"""arena.world'un varyanti: LiDAR'in GOREMEDIGI alcak moloz (3 cm) eklenir -> worlds/arena_low.*
LiDAR tarama duzlemi yerden ~4.5 cm'de; 3 cm'lik blok taramada gorunmez ama boceye takilir
(govde alti 1.25 cm, teker yaricapi 2.5 cm -> tirmanamaz).

Ciktilar: worlds/arena_low.world (baslangic noktalari arena.spawn), arena_low_gt.npy (+yaml),
          arena_low_lowmask.npy (sadece alcak moloz hucreleri), evidence/07_contact/arena_low_top.png
"""
import math
import os
import random
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
WS = os.path.expanduser(os.environ.get('BIYOBOT_WS', '~/biyobot_ws') + '')
N_LOW, LOW_H, CELL, CELLS, RES, ORIG = 20, 0.03, 0.65, 9, 0.05, -0.10

rng = random.Random(11)
world = open(f'{WS}/worlds/arena.world').read()
rubble_cells = {(int(a), int(b)) for a, b in re.findall(r'name="rubble(\d+)_(\d+)"', world)}
spawn = np.loadtxt(f'{WS}/worlds/arena.spawn')
spawn_cells = {(int(x // CELL), int(y // CELL)) for x, y, _ in spawn[:10]}
cands = [(i, j) for i in range(CELLS) for j in range(CELLS) if (i, j) not in rubble_cells | spawn_cells]
rng.shuffle(cands)
low = []
for k, (i, j) in enumerate(cands[:N_LOW]):
    a = rng.uniform(-math.pi, math.pi)
    cx, cy = (i + 0.5) * CELL + 0.17 * math.cos(a), (j + 0.5) * CELL + 0.17 * math.sin(a)
    low.append((cx, cy, rng.uniform(0.10, 0.18), rng.uniform(0.06, 0.12), rng.uniform(-math.pi, math.pi), f'low{k}'))

links = ''.join(f'''      <link name="{nm}">
        <pose>{cx:.4f} {cy:.4f} {LOW_H / 2:.4f} 0 0 {yaw:.4f}</pose>
        <collision name="c"><geometry><box><size>{sx:.4f} {sy:.4f} {LOW_H}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx:.4f} {sy:.4f} {LOW_H}</size></box></geometry>
          <material><script><uri>file://media/materials/scripts/gazebo.material</uri><name>Gazebo/Yellow</name></script></material></visual>
      </link>
''' for cx, cy, sx, sy, yaw, nm in low)
out = world.replace('    </model>\n  </world>', links + '    </model>\n  </world>')
out = out.replace('<world name="biyobot_arena">', '<world name="biyobot_arena_low">')
assert out != world
open(f'{WS}/worlds/arena_low.world', 'w').write(out)
# baslangic noktalari arena.spawn ile ayni: ayri kopya yazilmaz (start_sim.sh arena_* icin arena.spawn'i kullanir)

gt = np.load(f'{WS}/worlds/arena_gt.npy').copy()
n = gt.shape[0]
c_ = ORIG + (np.arange(n) + 0.5) * RES
PX, PY = np.meshgrid(c_, c_)
lowmask = np.zeros_like(gt)
for cx, cy, sx, sy, yaw, nm in low:
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = (PX - cx) * c + (PY - cy) * s, -(PX - cx) * s + (PY - cy) * c
    lowmask[(np.abs(lx) <= sx / 2) & (np.abs(ly) <= sy / 2)] = 1
np.save(f'{WS}/worlds/arena_low_gt.npy', np.maximum(gt, lowmask))
np.save(f'{WS}/worlds/arena_low_lowmask.npy', lowmask)
shutil.copy(f'{WS}/worlds/arena_gt.yaml', f'{WS}/worlds/arena_low_gt.yaml')

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import arena_draw
os.makedirs(f'{WS}/evidence/07_contact', exist_ok=True)
fig, ax = plt.subplots(figsize=(8, 8), dpi=120)
arena_draw.draw(ax, world=f'{WS}/worlds/arena_low.world')
ax.plot([], [], 's', color='#e6c229', label=f'alcak moloz {LOW_H * 100:.0f} cm (LiDAR gormez), {N_LOW} adet')
ax.plot([], [], 's', color='#b5651d', label='yuksek moloz (LiDAR gorur)')
ax.legend(loc='upper right', fontsize=8)
ax.set_title('arena_low: LiDAR tarama yuksekligi ~4.5 cm, alcak moloz 3 cm')
fig.tight_layout(); fig.savefig(f'{WS}/evidence/07_contact/arena_low_top.png')
print(f'{N_LOW} alcak blok eklendi, {int(lowmask.sum())} hucre')
