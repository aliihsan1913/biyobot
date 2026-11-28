#!/usr/bin/env python3
"""Temas katmani degerlendirmesi: 'bocek burada takildi (kacis refleksi)' = engel kaniti.
LiDAR'in goremedigi alcak molozu (arena_low) yakalayip yakalamadigini olcer.

Fuzyon (merkez): SLAM -> gecilen hucre bos -> temas hucresi dolu (sonradan gecilmediyse)
Konum: bocegin KENDI SLAM tahmini. Gercek konumla ayri bir tani da raporlanir (sensor mu, konum mu hatali?).

Kullanim: ARENA=arena_low contact_layer.py <kosu_klasoru> biyobot_1 [...]
Cikti: contact_layer.png, contact_metrics.json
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
from matplotlib.colors import ListedColormap
from scipy.ndimage import binary_dilation, label

sys.path.insert(0, os.path.dirname(__file__))
import arena_draw  # noqa: E402
import render_map as rm  # noqa: E402
import traversability as tv  # noqa: E402

AHEAD = 0.085   # traversability_node.CONTACT_AHEAD ile ayni
RAD = 0.05
WS = os.path.expanduser(os.environ.get('BIYOBOT_WS', '~/biyobot_ws') + '')


def stamp_points(pts):
    g = np.zeros(rm.WX.shape, bool)
    for x, y in pts:
        g |= np.hypot(rm.WX - x, rm.WY - y) <= RAD
    return g


def main():
    out, robots = sys.argv[1], sys.argv[2:]
    for ns in robots:
        p = f'{out}/{ns}_align.json'
        if os.path.exists(p):
            a = json.load(open(p))
            rm.ALIGN[ns] = (a['x'], a['y'], a['yaw'])
    lowmask = np.load(f'{WS}/worlds/{rm.ARENA}_lowmask.npy').astype(bool)
    blocks, nblk = label(lowmask)

    lat = rm.latest_per_ns(sorted(glob.glob(f'{out}/maps/*.npz')), robots)
    slam = rm.fuse([rm.to_world_grid(p, ns) for ns, (_, p) in lat.items()])
    trav, _ = tv.traversed_grid(out, robots)
    trav &= rm.INSIDE
    base = slam.copy()
    base[trav] = 0

    est, true = [], []
    per = {}
    for r in csv.DictReader(open(f'{out}/bumps.csv')):
        ns = r['ns']
        per[ns] = per.get(ns, 0) + 1
        true.append((float(r['x']) + AHEAD * math.cos(float(r['yaw'])),
                     float(r['y']) + AHEAD * math.sin(float(r['yaw']))))
        if os.environ.get('POSE') == 'uwb':
            # Faz 2: UWB-EKF pozu, dogrudan dunya (capa) cercevesinde; hizalama gerekmez
            if r.get('ux'):
                wx, wy, wyaw = float(r['ux']), float(r['uy']), float(r['uyaw'])
                est.append((wx + AHEAD * math.cos(wyaw), wy + AHEAD * math.sin(wyaw)))
        elif r.get('sx') and ns in rm.ALIGN:
            x0, y0, th = rm.ALIGN[ns]
            sx, sy, syaw = float(r['sx']), float(r['sy']), float(r['syaw'])
            c, s = math.cos(th), math.sin(th)
            wx, wy, wyaw = x0 + c * sx - s * sy, y0 + s * sx + c * sy, syaw + th
            est.append((wx + AHEAD * math.cos(wyaw), wy + AHEAD * math.sin(wyaw)))
    cont = stamp_points(est) & ~trav
    cont_true = stamp_points(true)

    occ_d = binary_dilation(rm.GT_OCC, iterations=2)
    low_d = binary_dilation(lowmask, iterations=2)

    def detected(layer):
        hit = set(np.unique(blocks[binary_dilation(layer, iterations=2) & (blocks > 0)])) - {0}
        return len(hit)

    # karsilasilan alcak bloklar: gercek iz bloga 15 cm'den yakin gecti mi
    met = set()
    for r in csv.DictReader(open(f'{out}/track.csv')):
        x, y = float(r['x']), float(r['y'])
        i, j = int((y - rm.ORIG) / rm.RES), int((x - rm.ORIG) / rm.RES)
        w = 3
        sub = blocks[max(i - w, 0):i + w + 1, max(j - w, 0):j + w + 1]
        met |= set(np.unique(sub)) - {0}

    fused = base.copy()
    fused[cont] = 100
    # LiDAR'in (SLAM) bir alcak blogun kendi hucrelerini dolu isaretledigi blok sayisi
    lidar_low = len(set(np.unique(blocks[(slam == 100) & lowmask])) - {0})
    res = {
        'temas_olayi': int(sum(per.values())),
        'robot_basina_temas': per,
        'temas_hucresi': int(cont.sum()),
        'temas_kesinlik_yuzde (bir engelin 10 cm yakininda)': round(100 * float((cont & occ_d).sum() / max(cont.sum(), 1)), 1),
        'temas_kesinlik_gercek_pozla_yuzde (tani)': round(100 * float((cont_true & occ_d).sum() / max(cont_true.sum(), 1)), 1),
        'alcak_blok_toplam': int(nblk),
        'alcak_blok_karsilasilan (iz 15 cm yakindan gecti)': len(met),
        'alcak_blok_LiDAR_ile_dolu_gorulen': lidar_low,
        'alcak_blok_temas_ile_bulunan': detected(cont),
        'alcak_blok_temas_ile_bulunan_gercek_pozla (tani)': detected(cont_true),
        'temaslarin_alcak_moloz_kaynakli_yuzde': round(100 * float((cont & low_d).sum() / max(cont.sum(), 1)), 1),
        'alcak_moloz_hucre_dolu_isaretli_once_yuzde': round(100 * float(((base == 100) & lowmask).sum() / lowmask.sum()), 1),
        'alcak_moloz_hucre_dolu_isaretli_sonra_yuzde': round(100 * float(((fused == 100) & lowmask).sum() / lowmask.sum()), 1),
        'once': {k: rm.metrics(base)[k] for k in ('kapsama_serbest_alan_yuzde', 'yanlis_bos_yuzde', 'IoU_serbest',
                                                   'IoU_dolu_bilinen_bolge_1hucre_tolerans')},
        'sonra': {k: rm.metrics(fused)[k] for k in ('kapsama_serbest_alan_yuzde', 'yanlis_bos_yuzde', 'IoU_serbest',
                                                     'IoU_dolu_bilinen_bolge_1hucre_tolerans')},
    }
    json.dump(res, open(f'{out}/contact_metrics.json', 'w'), indent=2, ensure_ascii=False)

    ext = [rm.ORIG, rm.ORIG + rm.n * rm.RES, rm.ORIG, rm.ORIG + rm.n * rm.RES]
    cmap = ListedColormap(['#9e9e9e', '#ffffff', '#111111'])
    img = lambda f: np.where(f == -1, 0, np.where(f == 0, 1, 2))  # noqa: E731
    fig, axes = plt.subplots(1, 2, figsize=(15, 7.5), dpi=120)
    ax = axes[0]
    arena_draw.draw(ax, alpha=0.45)
    lay = np.zeros(rm.WX.shape, int)
    lay[cont] = 3
    lay[cont & occ_d] = 2
    lay[cont & low_d] = 1
    ax.imshow(np.ma.masked_where(lay == 0, lay), origin='lower', extent=ext, interpolation='nearest',
              cmap=ListedColormap(['#2ca02c', '#1f77b4', '#d62728']), vmin=1, vmax=3, alpha=0.9)
    for lbl, c in (('temas: alcak moloz (LiDAR gormez)', '#2ca02c'), ('temas: duvar/yuksek moloz', '#1f77b4'),
                   ('temas: yakinda engel yok (hata)', '#d62728'), ('alcak moloz 3 cm (gercek)', '#e6c229')):
        ax.plot([], [], 's', color=c, label=lbl)
    ax.legend(loc='upper right', fontsize=7.5)
    ax.set_title(f'Temas katmani: {res["temas_olayi"]} olay, {res["temas_hucresi"]} hucre\n'
                 f'alcak blok: {res["alcak_blok_temas_ile_bulunan"]}/{nblk} temasla bulundu '
                 f'(LiDAR: {lidar_low}/{nblk}; {len(met)} bloga yaklasildi)', fontsize=10)
    ax = axes[1]
    ax.imshow(img(fused), origin='lower', cmap=cmap, vmin=0, vmax=2, extent=ext, interpolation='nearest')
    ax.imshow(np.ma.masked_where(~lowmask, lowmask), origin='lower', extent=ext, interpolation='nearest',
              cmap=ListedColormap(['#e6c229']), alpha=0.55)
    ax.set_title('SONRA: LiDAR + gecilebilirlik + temas (sari = gercek alcak moloz)\n'
                 f'alcak moloz hucrelerinin dolu isaretlenen kismi: %{res["alcak_moloz_hucre_dolu_isaretli_once_yuzde"]}'
                 f' -> %{res["alcak_moloz_hucre_dolu_isaretli_sonra_yuzde"]}', fontsize=10)
    for a in axes:
        a.set_xlim(-0.2, 6.05); a.set_ylim(-0.2, 6.05); a.set_aspect('equal')
        a.set_xlabel('x [m]'); a.set_ylabel('y [m]')
    fig.tight_layout(); fig.savefig(f'{out}/contact_layer.png'); plt.close(fig)
    print(json.dumps(res, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
