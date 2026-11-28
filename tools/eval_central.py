#!/usr/bin/env python3
"""Merkez haritaci (central_mapper_node) degerlendirmesi. Gercek harita/konum YALNIZCA burada kullanilir.

Kullanim: [ARENA=arena_low] eval_central.py <kosu_klasoru>
Girdi: central_maps/map_final.npz (yoksa en sonuncusu), central_track.csv, central_bumps.csv, track.csv (gercek konum)
Cikti: central_metrics.json, central_map.png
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

OCC_T, FREE_T = 0.85, -0.85
AHEAD, RAD = 0.085, 0.05


def fit(a, fill):
    """merkez izgarasini (ayni orijin/cozunurluk) degerlendirme izgarasi boyutuna kirp/doldur."""
    out = np.full((rm.n, rm.n), fill, a.dtype)
    k = min(rm.n, a.shape[0])
    out[:k, :k] = a[:k, :k]
    return out


def compose(L, trav, contact, use_trav, use_contact):
    g = np.full(L.shape, -1, np.int16)
    g[L < FREE_T] = 0
    occ = L > OCC_T
    if use_trav:
        g[trav] = 0
        occ &= ~trav
    if use_contact:
        occ |= contact            # temas gecilse de kalir (bocek alcak molozun ustune tirmanabiliyor)
    g[occ] = 100
    return g


def main():
    out = sys.argv[1]
    f = f'{out}/central_maps/map_final.npz'
    if not os.path.exists(f):
        f = sorted(glob.glob(f'{out}/central_maps/map_*.npz'))[-1]
    d = np.load(f)
    L, trav, contact = fit(d['L'], 0.0), fit(d['trav'], False), fit(d['contact'], False)
    variants = {
        'sadece_LiDAR': compose(L, trav, contact, False, False),
        'LiDAR+gecilebilirlik': compose(L, trav, contact, True, False),
        'LiDAR+gecilebilirlik+temas': compose(L, trav, contact, True, True),
    }
    keys = ('kapsama_serbest_alan_yuzde', 'yanlis_bos_yuzde', 'yanlis_bos_1hucre_tolerans_yuzde', 'IoU_serbest',
            'IoU_dolu_bilinen_bolge_1hucre_tolerans')
    res = {'harita_dosyasi': os.path.basename(f), 'islenen_tarama': int(d['scans']),
           'eslestirme_ile_duzeltilen': int(d['matched']) if 'matched' in d else None,
           'harita': {k: {m: rm.metrics(g)[m] for m in keys} for k, g in variants.items()}}

    # konum hatasi: merkez tahmini vs gercek (ayni bocek, en yakin zaman)
    gt = {}
    for r in csv.DictReader(open(f'{out}/track.csv')):
        gt.setdefault(r['ns'], []).append((float(r['t']), float(r['x']), float(r['y']), float(r['yaw'])))
    gt = {ns: np.array(v) for ns, v in gt.items()}
    pe, ye, per = [], [], {}
    for r in csv.DictReader(open(f'{out}/central_track.csv')):
        G = gt.get(r['ns'])
        if G is None:
            continue
        k = int(np.argmin(abs(G[:, 0] - float(r['t']))))
        if abs(G[k, 0] - float(r['t'])) > 0.15:
            continue
        e = math.hypot(float(r['ux']) - G[k, 1], float(r['uy']) - G[k, 2])
        pe.append(e)
        ye.append(abs(math.degrees((float(r['uyaw']) - G[k, 3] + math.pi) % (2 * math.pi) - math.pi)))
        per.setdefault(r['ns'], []).append(e)
    pe, ye = np.array(pe), np.array(ye)
    # konum bulunan zaman: gercek iz orneklerinin kacinda 0.3 sn icinde merkez tahmini var
    et = {}
    for r in csv.DictReader(open(f'{out}/central_track.csv')):
        et.setdefault(r['ns'], []).append(float(r['t']))
    hit = tot = 0
    for ns, G in gt.items():
        E = np.sort(np.array(et.get(ns, [-1e9])))
        k = np.clip(np.searchsorted(E, G[:, 0]), 1, len(E) - 1) if len(E) > 1 else np.zeros(len(G), int)
        dmin = np.minimum(abs(E[k] - G[:, 0]), abs(E[k - 1] - G[:, 0])) if len(E) > 1 else abs(E[0] - G[:, 0])
        hit += int((dmin < 0.3).sum())
        tot += len(G)
    res['konum_bulunan_zaman_yuzde'] = round(100 * hit / max(tot, 1), 1)
    if os.path.exists(f'{out}/central_roles.csv'):
        R = list(csv.DictReader(open(f'{out}/central_roles.csv')))
        res['kurbaga'] = {'capa_atama': sum(r['rol'] == 'capa' for r in R),
                          'capa_birakma': sum(r['rol'] == 'kasif' for r in R),
                          'birakma_nedeni': {k: sum(1 for r in R if r['rol'] == 'kasif' and r.get('neden') == k)
                                             for k in {r.get('neden') for r in R if r['rol'] == 'kasif'}},
                          'en_uzak_capa_giristen_m': round(max([math.hypot(float(r['x']), float(r['y']))
                                                                for r in R if r['rol'] == 'capa'] or [0]), 2)}
    res['konum'] = {'ortanca_m': round(float(np.median(pe)), 3), 'p95_m': round(float(np.percentile(pe, 95)), 3),
                    'yon_ortanca_deg': round(float(np.median(ye)), 1),
                    'robot_ortanca_m': {ns: round(float(np.median(v)), 3) for ns, v in sorted(per.items())}}

    # temas: merkez pozuyla temas noktasi; gercek pozla tani
    occ_d = binary_dilation(rm.GT_OCC, iterations=2)
    B = list(csv.DictReader(open(f'{out}/central_bumps.csv')))
    n_bug = sum(1 for r in B if r.get('tur') == 'bocek')
    est = [(float(r['ux']) + AHEAD * math.cos(float(r['uyaw'])), float(r['uy']) + AHEAD * math.sin(float(r['uyaw'])))
           for r in B if r.get('tur', 'engel') == 'engel']

    def stamp(pts):
        g = np.zeros(rm.WX.shape, bool)
        for x, y in pts:
            g |= np.hypot(rm.WX - x, rm.WY - y) <= RAD
        return g
    cont = stamp(est)
    res['zupt_tarama'] = int(d['static']) if 'static' in d else None
    res['temas'] = {'olay_engel': len(est), 'olay_bocek_bocek (haritaya yazilmadi)': n_bug, 'hucre': int(cont.sum()),
                    'kesinlik_yuzde (engelin 10 cm yakininda)': round(100 * float((cont & occ_d).sum() / max(cont.sum(), 1)), 1)}
    lm = f'{rm.WS}/worlds/{rm.ARENA}_lowmask.npy'
    if os.path.exists(lm):
        blocks, nblk = label(np.load(lm).astype(bool))
        res['temas']['alcak_blok_bulunan'] = len(set(np.unique(blocks[binary_dilation(cont, iterations=2) & (blocks > 0)])) - {0})
        res['temas']['alcak_blok_toplam'] = int(nblk)
    json.dump(res, open(f'{out}/central_metrics.json', 'w'), indent=2, ensure_ascii=False)

    ext = [rm.ORIG, rm.ORIG + rm.n * rm.RES, rm.ORIG, rm.ORIG + rm.n * rm.RES]
    cmap = ListedColormap(['#9e9e9e', '#ffffff', '#111111'])
    fig, axes = plt.subplots(1, 2, figsize=(15, 7.5), dpi=110)
    g = variants['LiDAR+gecilebilirlik+temas']
    axes[0].imshow(np.where(g == -1, 0, np.where(g == 0, 1, 2)), origin='lower', cmap=cmap, vmin=0, vmax=2,
                   extent=ext, interpolation='nearest')
    m = res['harita']['LiDAR+gecilebilirlik+temas']
    axes[0].set_title(f'MERKEZ HARITASI (SLAM yok: UWB + jiroskop + teker)\nkapsama %{m["kapsama_serbest_alan_yuzde"]}, '
                      f'IoU {m["IoU_serbest"]}, yanlis bos %{m["yanlis_bos_yuzde"]}')
    arena_draw.draw(axes[1], alpha=0.35)
    axes[1].imshow(np.ma.masked_where(g != 100, g), origin='lower', extent=ext, interpolation='nearest',
                   cmap=ListedColormap(['#d62728']), alpha=0.6)
    axes[1].set_title(f'kirmizi = merkezin dolu dedigi hucre, gri = gercek arena\n'
                      f'konum hatasi ortanca {res["konum"]["ortanca_m"]} m, yon {res["konum"]["yon_ortanca_deg"]} deg')
    for a in axes:
        a.set_xlim(-0.2, rm.ARENA_W + 0.2); a.set_ylim(-0.2, rm.ARENA_W + 0.2); a.set_aspect('equal')
    fig.tight_layout(); fig.savefig(f'{out}/central_map.png'); plt.close(fig)
    print(json.dumps(res, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
