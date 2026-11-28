#!/usr/bin/env python3
"""Offline harita render + ground-truth karsilastirma (gzclient/RViz gerektirmez).

Kullanim: render_map.py <kanit_klasoru> biyobot_1 [biyobot_2 ...]
Girdi:  <klasor>/maps/<ns>_<t>.npz (map_recorder.py), <klasor>/track.csv (track_logger.py)
Cikti:  map_world.png, coverage_time.png/.csv, timelapse.gif, metrics.json

Her robotun haritasi kendi {ns}/map frame'indedir (= bocegin baslangic pozu). Dunya
koordinatina baslangic pozu (arena.spawn) ile tasinir ve MERKEZDE birlestirilir:
  dolu  : herhangi bir robot dolu dediyse
  bos   : en az bir robot bos dediyse ve kimse dolu demediyse
Bu, bocekler yorum yapmaz / merkez fuzyon yapar ilkesinin en basit hali.
"""
import csv
import glob
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import PillowWriter
from matplotlib.colors import ListedColormap
from scipy.ndimage import binary_dilation

sys.path.insert(0, os.path.dirname(__file__))
import arena_draw  # noqa: E402

WS = os.path.expanduser(os.environ.get('BIYOBOT_WS', '~/biyobot_ws') + '')
ARENA = os.environ.get('ARENA', 'arena')           # ARENA=arena_low -> alcak molozlu varyant
GT = np.load(f'{WS}/worlds/{ARENA}_gt.npy')        # 1 = dolu, [y, x]
RES, ORIG = 0.05, -0.10                             # arena_gt.yaml ile ayni
ARENA_W = 5.85                                      # dunya boyu; buyuk dunyalarda _gt.yaml 'arena_w:' satirindan
for _l in open(f'{WS}/worlds/{ARENA}_gt.yaml'):
    if _l.startswith('arena_w:'):
        ARENA_W = float(_l.split(':')[1])
SPAWN = np.loadtxt(f'{WS}/worlds/arena.spawn')
n = GT.shape[0]
cx = ORIG + (np.arange(n) + 0.5) * RES
WX, WY = np.meshgrid(cx, cx)                        # dunya hucre merkezleri
INSIDE = (WX > 0.03) & (WX < ARENA_W - 0.03) & (WY > 0.03) & (WY < ARENA_W - 0.03)
GT_FREE = INSIDE & (binary_dilation(GT == 1, iterations=1) == 0)   # duvar kenari payi
GT_OCC = GT == 1
ALIGN = {}


def to_world_grid(npz, ns):
    """Robot haritasini dunya izgarasina orneklendir: -1 bilinmiyor, 0 bos, 100 dolu."""
    k = int(ns.split('_')[1]) - 1
    x0, y0, yaw0 = ALIGN.get(ns, SPAWN[k])
    d = np.load(npz)
    data, res = d['data'], float(d['resolution'])
    ox, oy, oyaw = float(d['ox']), float(d['oy']), float(d['oyaw'])
    # dunya -> map frame (baslangic pozunun tersi)
    dx, dy = WX - x0, WY - y0
    c, s = math.cos(-yaw0), math.sin(-yaw0)
    mx, my = c * dx - s * dy, s * dx + c * dy
    # map frame -> grid indeksi (origin donusu genelde 0)
    c2, s2 = math.cos(-oyaw), math.sin(-oyaw)
    gx, gy = c2 * (mx - ox) - s2 * (my - oy), s2 * (mx - ox) + c2 * (my - oy)
    j, i = np.floor(gx / res).astype(int), np.floor(gy / res).astype(int)
    ok = (i >= 0) & (i < data.shape[0]) & (j >= 0) & (j < data.shape[1])
    out = np.full(WX.shape, -1, np.int16)
    out[ok] = data[i[ok], j[ok]]
    out[(out > 0) & (out < 50)] = 0
    out[out >= 50] = 100
    return out


def fuse(grids):
    f = np.full(WX.shape, -1, np.int16)
    for g in grids:
        f[(g == 0) & (f == -1)] = 0
    for g in grids:
        f[g == 100] = 100
    return f


def metrics(f):
    occ, free = f == 100, f == 0
    gt_occ_d = binary_dilation(GT_OCC, iterations=1)
    occ_in = occ & binary_dilation(INSIDE, iterations=2)
    m = {}
    m['kapsama_serbest_alan_yuzde'] = round(100 * float((free & GT_FREE).sum() / GT_FREE.sum()), 1)
    m['yanlis_bos_yuzde'] = round(100 * float((free & GT_OCC).sum() / max(free.sum(), 1)), 2)
    # ayni olcu, duvar yuzeyindeki 1 hucre (5 cm) haric: IoU_dolu ile ayni tolerans
    deep = GT_OCC & ~binary_dilation(~GT_OCC, iterations=1)
    m['yanlis_bos_1hucre_tolerans_yuzde'] = round(100 * float((free & deep).sum() / max(free.sum(), 1)), 2)
    m['duvar_kesinlik_yuzde'] = round(100 * float((occ_in & gt_occ_d).sum() / max(occ_in.sum(), 1)), 1)
    # duvar duyarliligi: GT duvar hucrelerinden, bocegin gordugu bolgeye (bos hucreye komsu) olanlar
    seen_wall = GT_OCC & binary_dilation(free, iterations=2) & binary_dilation(INSIDE, iterations=2)
    m['gorulen_duvar_yakalama_yuzde'] = round(
        100 * float((seen_wall & binary_dilation(occ, iterations=1)).sum() / max(seen_wall.sum(), 1)), 1)
    known_gt = INSIDE & (f >= 0)
    pred_occ, true_occ = occ & known_gt, binary_dilation(GT_OCC, iterations=1) & known_gt
    m['IoU_serbest'] = round(float(((f == 0) & GT_FREE).sum() / ((f == 0) & INSIDE | GT_FREE).sum()), 3)
    m['IoU_dolu_bilinen_bolge_1hucre_tolerans'] = round(
        float((pred_occ & true_occ).sum() / max((pred_occ | (GT_OCC & known_gt)).sum(), 1)), 3)
    return m


def latest_per_ns(files, robots, t_max=None):
    best = {}
    for p in files:
        base = os.path.basename(p)[:-4]
        ns, t = base.rsplit('_', 1)[0], float(base.rsplit('_', 1)[1])
        if ns in robots and (t_max is None or t <= t_max) and t >= best.get(ns, (-1, ''))[0]:
            best[ns] = (t, p)
    return best


def main():
    out, robots = sys.argv[1], sys.argv[2:] or ['biyobot_1']
    # Degerlendirme hizalamasi: align_from_bag.py ciktisi varsa onu kullan (yoksa bilinen baslangic pozu)
    for ns in robots:
        p = f'{out}/{ns}_align.json'
        if os.path.exists(p):
            a = json.load(open(p))
            ALIGN[ns] = (a['x'], a['y'], a['yaw'])
    files = sorted(glob.glob(f'{out}/maps/*.npz'))
    if not files:
        sys.exit('harita yok: ' + out)
    times = sorted({float(os.path.basename(p)[:-4].rsplit('_', 1)[1]) for p in files})
    t0 = times[0]
    tracks = {}
    if os.path.exists(f'{out}/track.csv'):
        for r in csv.DictReader(open(f'{out}/track.csv')):
            tracks.setdefault(r['ns'], []).append((float(r['t']), float(r['x']), float(r['y'])))

    # --- kapsama-zaman ---
    cov_rows, frames = [], []
    step_t = max(5.0, (times[-1] - t0) / 60)
    tt = t0
    while tt <= times[-1] + 1e-6:
        lat = latest_per_ns(files, robots, tt)
        f = fuse([to_world_grid(p, ns) for ns, (_, p) in lat.items()])
        m = metrics(f)
        cov_rows.append((round(tt - t0, 1), m['kapsama_serbest_alan_yuzde']))
        frames.append((tt - t0, f))
        tt += step_t
    lat = latest_per_ns(files, robots)
    final = fuse([to_world_grid(p, ns) for ns, (_, p) in lat.items()])
    m = metrics(final)
    m['robot_sayisi'] = len(robots)
    m['sure_sn'] = round(times[-1] - t0, 1)
    m['harita_mesaji'] = len(files)
    with open(f'{out}/coverage_time.csv', 'w') as fh:
        fh.write('t_sn,kapsama_yuzde\n' + ''.join(f'{a},{b}\n' for a, b in cov_rows))

    cmap = ListedColormap(['#9e9e9e', '#ffffff', '#111111'])
    def show(ax, f, tmax=None, title=''):
        img = np.where(f == -1, 0, np.where(f == 0, 1, 2))
        ax.imshow(img, origin='lower', cmap=cmap, vmin=0, vmax=2,
                  extent=[ORIG, ORIG + n * RES, ORIG, ORIG + n * RES], interpolation='nearest')
        for k, (ns, tr) in enumerate(sorted(tracks.items())):
            pts = np.array([(x, y) for (t, x, y) in tr if tmax is None or t - tracks_t0 <= tmax])
            if len(pts):
                ax.plot(pts[:, 0], pts[:, 1], lw=0.9, color=plt.cm.tab10(k % 10), alpha=0.85)
                ax.plot(pts[-1, 0], pts[-1, 1], 'o', ms=4, color=plt.cm.tab10(k % 10))
        ax.set_xlim(-0.2, 6.05); ax.set_ylim(-0.2, 6.05); ax.set_aspect('equal')
        ax.set_title(title, fontsize=10)

    global tracks_t0
    tracks_t0 = min([tr[0][0] for tr in tracks.values()], default=0.0)

    fig, axes = plt.subplots(1, 2, figsize=(15, 7.5), dpi=130)
    show(axes[0], final, title=f'SLAM haritasi (merkez fuzyon, {len(robots)} bocek, {m["sure_sn"]:.0f} sn)\n'
                               'beyaz=bos  siyah=dolu  gri=bilinmiyor  cizgi=bocek izi')
    arena_draw.draw(axes[1], alpha=0.35)
    show_occ = np.ma.masked_where(final != 100, final)
    axes[1].imshow(show_occ, origin='lower', cmap=ListedColormap(['red']),
                   extent=[ORIG, ORIG + n * RES, ORIG, ORIG + n * RES], interpolation='nearest', alpha=0.9)
    axes[1].set_title('Karsilastirma: gercek arena (soluk) + SLAM dolu hucreleri (kirmizi)', fontsize=10)
    txt = '\n'.join(f'{k}: {v}' for k, v in m.items())
    axes[1].text(0.02, 0.02, txt, transform=axes[1].transAxes, fontsize=7.5, family='monospace',
                 va='bottom', bbox=dict(fc='white', alpha=0.85))
    for a in axes:
        a.set_xlabel('x [m]'); a.set_ylabel('y [m]')
    fig.tight_layout(); fig.subplots_adjust(top=0.9); fig.savefig(f'{out}/map_world.png'); plt.close(fig)

    fig, ax = plt.subplots(figsize=(7, 4), dpi=120)
    ax.plot([a for a, b in cov_rows], [b for a, b in cov_rows], lw=2)
    ax.set_xlabel('zaman [sn]'); ax.set_ylabel('serbest alan kapsamasi [%]'); ax.grid(alpha=0.3)
    ax.set_title(f'Kapsama - zaman ({len(robots)} bocek)')
    fig.tight_layout(); fig.savefig(f'{out}/coverage_time.png'); plt.close(fig)

    fig, ax = plt.subplots(figsize=(6, 6), dpi=90)
    writer = PillowWriter(fps=6)
    with writer.saving(fig, f'{out}/timelapse.gif', dpi=90):
        for (tt, f), (_, cov) in zip(frames, cov_rows):
            ax.clear()
            show(ax, f, tmax=tt, title=f't = {tt:5.0f} sn   kapsama %{cov:.1f}')
            writer.grab_frame()
    plt.close(fig)
    json.dump(m, open(f'{out}/metrics.json', 'w'), indent=2, ensure_ascii=False)
    print(json.dumps(m, ensure_ascii=False))


if __name__ == '__main__':
    main()
