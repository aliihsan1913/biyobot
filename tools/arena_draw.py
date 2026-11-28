"""arena.world'deki kutulari okuyup matplotlib eksenine cizer (analiz araclari icin ortak)."""
import math
import os
import re

from matplotlib.patches import Polygon

ARENA = os.environ.get('ARENA', 'arena')   # ARENA=arena_low -> alcak molozlu varyant
WORLD = os.path.expanduser(os.environ.get('BIYOBOT_WS', '~/biyobot_ws') + f'/worlds/{ARENA}.world')


def color(name):
    if name.startswith(('w', 'outer')):
        return '#444'
    return '#e6c229' if name.startswith('low') else '#b5651d'


def boxes(world=WORLD):
    txt = open(world).read()
    out = []
    for m in re.finditer(r'<link name="([^"]+)">\s*<pose>([^<]+)</pose>.*?<size>([^<]+)</size>', txt, re.S):
        name = m.group(1)
        x, y, _, _, _, yaw = map(float, m.group(2).split())
        sx, sy, _ = map(float, m.group(3).split())
        out.append((name, x, y, sx, sy, yaw))
    return out


def draw(ax, world=WORLD, alpha=1.0):
    hi = 6.05
    for name, cx, cy, sx, sy, yaw in boxes(world):
        c, s = math.cos(yaw), math.sin(yaw)
        pts = [(cx + dx * c - dy * s, cy + dx * s + dy * c)
               for dx, dy in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]
        ax.add_patch(Polygon(pts, closed=True, alpha=alpha, color=color(name)))
        hi = max(hi, cx + 0.2, cy + 0.2)
    ax.set_aspect('equal')
    ax.set_xlim(-0.2, hi)
    ax.set_ylim(-0.2, hi)
