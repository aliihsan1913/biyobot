#!/usr/bin/env python3
"""track.csv'deki SLAM pozlarini gercek konumla eslestirip dunya<-map donusumunu (Kabsch) ve hatalari hesaplar.
SADECE degerlendirme icin (bocek gercek konumu bilmez).
Kullanim: align_from_track.py <kanit_klasoru> biyobot_1 [biyobot_2 ...]
Cikti: <klasor>/<ns>_align.json
"""
import csv
import json
import math
import sys

import numpy as np


def kabsch(P, Q):
    pc, qc = P.mean(0), Q.mean(0)
    U, _, Vt = np.linalg.svd((P - pc).T @ (Q - qc))
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1
        R = Vt.T @ U.T
    return R, qc - R @ pc


def main():
    out, robots = sys.argv[1], sys.argv[2:]
    rows = {}
    for r in csv.DictReader(open(f'{out}/track.csv')):
        rows.setdefault(r['ns'], []).append(r)
    allres = {}
    for ns in robots:
        R_ = [r for r in rows.get(ns, []) if r.get('sx')]
        if len(R_) < 10:
            print(f'{ns}: yetersiz SLAM pozu ({len(R_)})')
            continue
        S = np.array([[float(r['sx']), float(r['sy'])] for r in R_])
        G = np.array([[float(r['x']), float(r['y'])] for r in R_])
        R, t = kabsch(S, G)
        e = np.linalg.norm(S @ R.T + t - G, axis=1)
        O = [r for r in rows[ns] if r.get('ox')]
        oe = float('nan')
        if O:   # odometri: sadece ilk pozla hizala
            g0, o0 = O[0], O[0]
            d = float(g0['yaw']) - float(o0['oyaw'])
            c, s = math.cos(d), math.sin(d)
            ox = np.array([[float(r['ox']) - float(o0['ox']), float(r['oy']) - float(o0['oy'])] for r in O])
            ow = ox @ np.array([[c, -s], [s, c]]).T + [float(g0['x']), float(g0['y'])]
            og = np.array([[float(r['x']), float(r['y'])] for r in O])
            oe = float(np.linalg.norm(ow - og, axis=1)[-1])
        res = dict(x=float(t[0]), y=float(t[1]), yaw=float(math.atan2(R[1, 0], R[0, 0])),
                   ATE_slam_rmse_m=round(float(np.sqrt((e ** 2).mean())), 3),
                   ATE_slam_max_m=round(float(e.max()), 3),
                   odom_hata_son_m=round(oe, 3), eslesen_poz=len(R_))
        json.dump(res, open(f'{out}/{ns}_align.json', 'w'), indent=2)
        allres[ns] = res
    json.dump(allres, open(f'{out}/align_all.json', 'w'), indent=2)
    if allres:
        a = np.array([v['ATE_slam_rmse_m'] for v in allres.values()])
        print(f'ATE_slam_rmse ortanca {np.median(a):.3f} m, en kotu {a.max():.3f} m ({len(a)} robot)')


if __name__ == '__main__':
    main()
