#!/usr/bin/env python3
"""Merkez haritayi kaydedilmis taramalardan (central_scans.npz) farkli parametrelerle yeniden kur ve olc.
Pozlar canli kosudaki merkez tahminidir (gercek konum KULLANILMAZ); degisen yalnizca haritaya isleme kurali.
Not: canlida harita NLOS duzeltmesine geri beslenir; replay bu etkiyi icermez.

Kullanim: replay_map.py <kosu_klasoru> [ayar=deger ...]   or. replay_map.py evidence/10_uwb/central_50b free_r=1.5 margin=2
Ayarlar:
  free_r   : bos isaretleme menzili [m] (varsayilan 3.0)
  occ_r    : dolu isaretleme menzili [m] (3.0)
  margin   : carpma noktasinin bu kadar hucre gerisine kadar bos yazilmaz (0.5)
  lf, lo   : log-odds bos / dolu artisi (-0.4 / 0.85)
  sticky   : >0 ise L bu esigin ustundeyse bos guncellemesi uygulanmaz (dolu hucre 'yapisir'); 0 = kapali
  sig_max  : poz belirsizligi (m) bundan buyukse tarama atlanir (0.30)
  occ_t    : dolu esigi (0.85); free_t: bos esigi (-0.85)
  dilate   : >0 ise son haritada dolu hucrelerin bu kadar komsusu 'bos' olmaktan cikarilir (bilinmiyor yapilir)
"""
import json
import os
import sys

import numpy as np
from scipy.ndimage import binary_dilation

sys.path.insert(0, os.path.dirname(__file__))
import render_map as rm  # noqa: E402

RES, ORIG, N = 0.05, -0.10, 125
LIDAR_X = 0.04
DEF = dict(free_r=3.0, occ_r=3.0, margin=0.5, lf=-0.4, lo=0.85, sticky=0.0, sig_max=0.30,
           occ_t=0.85, free_t=-0.85, dilate=0, match=0, mwin=0.10, mang=6.0, msig=0.05)


from scanmatch import field, refine  # noqa: E402,F401  (canli merkezle ayni kod)


def build(scans, P):
    d = np.load(scans)
    pose, R = d['pose'], d['ranges'].astype(np.float32)
    amin, ainc, rmin, rmax = d['meta']
    k = R.shape[1]
    steps = np.arange(0.0, 3.0, RES / 2)
    L = np.zeros((N, N), np.float32)
    used = 0
    F = None
    nref = 0
    for (t, idx, x, y, th, sp, sy), r in zip(pose, R):
        if sp > P['sig_max']:
            continue
        used += 1
        hit = (r < rmax - 0.01) & (r > rmin)
        if P['match']:
            if used % 100 == 1:
                F = field(L, P)
            x, y, th, ch = refine(F, x, y, th, r, hit, amin, ainc, P)
            nref += ch
        ang = th + amin + np.arange(k) * ainc
        ox, oy = x + LIDAR_X * np.cos(th), y + LIDAR_X * np.sin(th)
        rf = np.minimum(np.where(hit, r, rmax), P['free_r'])
        c, s = np.cos(ang), np.sin(ang)
        px = ox + steps[None, :] * c[:, None]
        py = oy + steps[None, :] * s[:, None]
        free = steps[None, :] < (rf[:, None] - RES * P['margin'])
        fi = np.floor((py[free] - ORIG) / RES).astype(int)
        fj = np.floor((px[free] - ORIG) / RES).astype(int)
        ok = (fi >= 0) & (fi < N) & (fj >= 0) & (fj < N)
        fidx = np.unique(fi[ok] * N + fj[ok])
        hh = hit & (r <= P['occ_r'])
        hi = np.floor((oy + r[hh] * s[hh] - ORIG) / RES).astype(int)
        hj = np.floor((ox + r[hh] * c[hh] - ORIG) / RES).astype(int)
        ok = (hi >= 0) & (hi < N) & (hj >= 0) & (hj < N)
        hidx = np.unique(hi[ok] * N + hj[ok])
        fidx = np.setdiff1d(fidx, hidx)
        Lf = L.ravel()
        if P['sticky'] > 0:
            fidx = fidx[Lf[fidx] < P['sticky']]
        Lf[fidx] += P['lf']
        Lf[hidx] += P['lo']
        np.clip(L, -4, 4, out=L)
    build.refined = nref
    return L, used


def to_grid(L, P):
    g = np.full((N, N), -1, np.int16)
    g[L < P['free_t']] = 0
    occ = L > P['occ_t']
    if P['dilate'] > 0:
        g[binary_dilation(occ, iterations=int(P['dilate'])) & (g == 0)] = -1
    g[occ] = 100
    out = np.full((rm.n, rm.n), -1, np.int16)
    k = min(rm.n, N)
    out[:k, :k] = g[:k, :k]
    return out


def main():
    run = sys.argv[1]
    P = dict(DEF)
    for a in sys.argv[2:]:
        k, v = a.split('=')
        P[k] = float(v)
    L, used = build(f'{run}/central_scans.npz', P)
    m = rm.metrics(to_grid(L, P))
    keys = ('kapsama_serbest_alan_yuzde', 'yanlis_bos_yuzde', 'IoU_serbest', 'IoU_dolu_bilinen_bolge_1hucre_tolerans')
    res = {k: m[k] for k in keys}
    res['tarama'] = used
    res['eslestirme_ile_duzeltilen'] = getattr(build, 'refined', 0)
    print(json.dumps({'ayar': {k: v for k, v in P.items() if v != DEF[k]}, **res}, ensure_ascii=False))


if __name__ == '__main__':
    main()
