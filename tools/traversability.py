#!/usr/bin/env python3
"""Adim 5: gecilebilirlik katmani. 'Bocek buradan gecti' = serbest alan kaniti.

Bocegin KENDI konum tahmini (SLAM pozu, track.csv sx/sy) kullanilir, gercek konum degil.
Govde izi (yaricap FOOT) icindeki hucreler 'gecildi' sayilir. Fuzyon kurali (merkezde):
  SLAM bilinmiyor + gecildi  -> bos   (LiDAR'in gormedigi yeni kanit)
  SLAM dolu       + gecildi  -> bos   (govde oradaydi: SLAM'in yanlis dolu dedigi hucre duzelir)
Gercek arena yalnizca DEGERLENDIRME icin kullanilir.

Kullanim: traversability.py <kosu_klasoru> biyobot_1 [biyobot_2 ...]
Cikti: <klasor>/traversability.png, traversability_metrics.json
"""
import csv
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap

sys.path.insert(0, os.path.dirname(__file__))
import render_map as rm  # noqa: E402

FOOT = 0.05   # m: govde merkezinden bu yaricap 'kesin gecildi' (govde 0.10 x 0.13 m, ihtiyatli)


def traversed_grid(out, robots):
    """dunya izgarasinda gecilen hucreler (SLAM pozu + degerlendirme hizalamasi ile)."""
    tr = np.zeros(rm.WX.shape, bool)
    rows = {}
    for r in csv.DictReader(open(f'{out}/track.csv')):
        if r.get('sx'):
            rows.setdefault(r['ns'], []).append((float(r['sx']), float(r['sy'])))
    paths = {}
    for ns in robots:
        if ns not in rm.ALIGN or ns not in rows:
            continue
        x0, y0, th = rm.ALIGN[ns]
        c, s = math.cos(th), math.sin(th)
        P = np.array(rows[ns])
        W = np.c_[x0 + c * P[:, 0] - s * P[:, 1], y0 + s * P[:, 0] + c * P[:, 1]]
        # ardisik noktalar arasini 2 cm adimla doldur
        dense = [W[0]]
        for a, b in zip(W[:-1], W[1:]):
            k = int(np.hypot(*(b - a)) / 0.02) + 1
            dense.extend(a + (b - a) * (np.arange(1, k + 1)[:, None] / k))
        D = np.array(dense)
        paths[ns] = W
        r = int(math.ceil(FOOT / rm.RES)) + 1
        ix = np.floor((D[:, 0] - rm.ORIG) / rm.RES).astype(int)
        iy = np.floor((D[:, 1] - rm.ORIG) / rm.RES).astype(int)
        for dx in range(-r, r + 1):
            for dy in range(-r, r + 1):
                jx, jy = ix + dx, iy + dy
                ok = (jx >= 0) & (jy >= 0) & (jx < tr.shape[1]) & (jy < tr.shape[0])
                cx = rm.ORIG + (jx[ok] + 0.5) * rm.RES
                cy = rm.ORIG + (jy[ok] + 0.5) * rm.RES
                near = np.hypot(cx - D[ok, 0], cy - D[ok, 1]) <= FOOT
                tr[jy[ok][near], jx[ok][near]] = True
    return tr, paths


def main():
    out, robots = sys.argv[1], sys.argv[2:]
    for ns in robots:
        p = f'{out}/{ns}_align.json'
        if os.path.exists(p):
            a = json.load(open(p))
            rm.ALIGN[ns] = (a['x'], a['y'], a['yaw'])
    import glob
    files = sorted(glob.glob(f'{out}/maps/*.npz'))
    lat = rm.latest_per_ns(files, robots)
    slam = rm.fuse([rm.to_world_grid(p, ns) for ns, (_, p) in lat.items()])
    tr, paths = traversed_grid(out, robots)
    tr &= rm.INSIDE

    new_info = tr & (slam == -1)
    fixed = tr & (slam == 100)
    fused = slam.copy()
    fused[tr] = 0

    gt_free = ~rm.GT_OCC
    m_before, m_after = rm.metrics(slam), rm.metrics(fused)
    res = {
        'gecilen_hucre': int(tr.sum()),
        'gecilen_hucre_gercekte_bos_yuzde': round(100 * float((tr & gt_free).sum() / max(tr.sum(), 1)), 1),
        'yeni_bilgi_hucre (SLAM bilinmiyor -> bos)': int(new_info.sum()),
        'yeni_bilgi_dogruluk_yuzde': round(100 * float((new_info & gt_free).sum() / max(new_info.sum(), 1)), 1),
        'duzeltilen_hucre (SLAM dolu -> bos)': int(fixed.sum()),
        'duzeltme_dogruluk_yuzde': round(100 * float((fixed & gt_free).sum() / max(fixed.sum(), 1)), 1),
        'once': {k: m_before[k] for k in ('kapsama_serbest_alan_yuzde', 'yanlis_bos_yuzde', 'IoU_serbest',
                                          'IoU_dolu_bilinen_bolge_1hucre_tolerans')},
        'sonra': {k: m_after[k] for k in ('kapsama_serbest_alan_yuzde', 'yanlis_bos_yuzde', 'IoU_serbest',
                                          'IoU_dolu_bilinen_bolge_1hucre_tolerans')},
    }
    json.dump(res, open(f'{out}/traversability_metrics.json', 'w'), indent=2, ensure_ascii=False)

    ext = [rm.ORIG, rm.ORIG + rm.n * rm.RES, rm.ORIG, rm.ORIG + rm.n * rm.RES]
    cmap = ListedColormap(['#9e9e9e', '#ffffff', '#111111'])
    def img(f):
        return np.where(f == -1, 0, np.where(f == 0, 1, 2))
    fig, axes = plt.subplots(1, 3, figsize=(20, 7), dpi=110)
    axes[0].imshow(img(slam), origin='lower', cmap=cmap, vmin=0, vmax=2, extent=ext, interpolation='nearest')
    axes[0].set_title(f'ONCE: sadece LiDAR (SLAM)\nkapsama %{res["once"]["kapsama_serbest_alan_yuzde"]}, '
                      f'IoU {res["once"]["IoU_serbest"]}')
    lay = np.zeros(rm.WX.shape, int)
    lay[tr] = 1
    lay[new_info] = 2
    lay[fixed] = 3
    lay[(new_info | fixed) & rm.GT_OCC] = 4
    axes[1].imshow(img(slam), origin='lower', cmap=cmap, vmin=0, vmax=2, extent=ext, interpolation='nearest', alpha=0.35)
    axes[1].imshow(np.ma.masked_where(lay == 0, lay), origin='lower', extent=ext, interpolation='nearest',
                   cmap=ListedColormap(['#9ecae1', '#2ca02c', '#1f77b4', '#d62728']), vmin=1, vmax=4)
    for lbl, c in (('gecildi (zaten biliniyordu)', '#9ecae1'), ('YENI: LiDAR gormedi, bocek gecti', '#2ca02c'),
                   ('DUZELTME: SLAM dolu sandi, bocek gecti', '#1f77b4'), ('hatali (gercekte dolu)', '#d62728')):
        axes[1].plot([], [], 's', color=c, label=lbl)
    axes[1].legend(loc='upper right', fontsize=8)
    axes[1].set_title(f'Gecilebilirlik katmani ({len(paths)} bocek izi, govde yaricapi {FOOT * 100:.0f} cm)\n'
                      f'yeni {int(new_info.sum())} hucre (%{res["yeni_bilgi_dogruluk_yuzde"]} dogru), '
                      f'duzeltme {int(fixed.sum())} hucre (%{res["duzeltme_dogruluk_yuzde"]} dogru)')
    axes[2].imshow(img(fused), origin='lower', cmap=cmap, vmin=0, vmax=2, extent=ext, interpolation='nearest')
    axes[2].set_title(f'SONRA: LiDAR + gecilebilirlik\nkapsama %{res["sonra"]["kapsama_serbest_alan_yuzde"]}, '
                      f'IoU {res["sonra"]["IoU_serbest"]}')
    for a in axes:
        a.set_xlim(-0.2, 6.05); a.set_ylim(-0.2, 6.05); a.set_aspect('equal')
        a.set_xlabel('x [m]'); a.set_ylabel('y [m]')
    fig.tight_layout(); fig.savefig(f'{out}/traversability.png'); plt.close(fig)
    print(json.dumps(res, ensure_ascii=False))


if __name__ == '__main__':
    main()
