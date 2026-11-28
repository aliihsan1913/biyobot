"""Tarama-harita eslestirmesi (merkez tarafi). Gercek haritayi/konumu KULLANMAZ; yalnizca merkezin kendi log-odds haritasini.
central_mapper_node.py (canli) ve tools/replay_map.py (offline) ayni kodu kullanir.
"""
import numpy as np
from scipy.ndimage import distance_transform_edt

RES, ORIG, N = 0.05, -0.10, 125
LIDAR_X = 0.04


def field(L, P):
    """olasilik alani: dolu hucreye uzaklikla azalan skor."""
    occ = L > P['occ_t']
    if occ.sum() < 20:
        return None
    d = distance_transform_edt(~occ) * RES
    return np.exp(-d ** 2 / (2 * P['msig'] ** 2)).astype(np.float32)


def refine(F, x, y, th, r, hit, amin, ainc, P):
    """tahmini pozun etrafinda kucuk pencerede korelatif arama. -> (x, y, th, duzeltildi_mi)"""
    if F is None or hit.sum() < 15:
        return x, y, th, False
    rr = r[hit]
    a0 = amin + np.nonzero(hit)[0] * ainc
    dxs = np.arange(-P['mwin'], P['mwin'] + 1e-6, RES / 2)
    DX, DY = np.meshgrid(dxs, dxs)
    DX, DY = DX.ravel(), DY.ravel()
    dts = np.radians(np.arange(-P['mang'], P['mang'] + 1e-6, 1.5))
    best, bp, base = -1.0, (x, y, th), None
    for dt in dts:
        t = th + dt
        ex = x + LIDAR_X * np.cos(t) + rr * np.cos(t + a0)
        ey = y + LIDAR_X * np.sin(t) + rr * np.sin(t + a0)
        J = np.floor((ex[None, :] + DX[:, None] - ORIG) / RES).astype(int)
        I = np.floor((ey[None, :] + DY[:, None] - ORIG) / RES).astype(int)
        n = F.shape[0]          # izgara boyu haritadan (buyuk magarada 238)
        ok = (I >= 0) & (I < n) & (J >= 0) & (J < n)
        S = np.where(ok, F[np.clip(I, 0, n - 1), np.clip(J, 0, n - 1)], 0).sum(1)
        k = int(np.argmax(S))
        if abs(dt) < 1e-9:
            base = S[len(S) // 2]
        if S[k] > best:
            best, bp = S[k], (x + DX[k], y + DY[k], t)
    if base is not None and best > base * 1.05 + 1.0:   # ancak belirgin iyilesme varsa kabul
        return bp[0], bp[1], bp[2], True
    return x, y, th, False
