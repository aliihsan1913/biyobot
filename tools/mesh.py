#!/usr/bin/env python3
"""Faz 2 / adim 3: mesh haberlesme modeli (SIMULASYON tarafi). Bocekler veriyi bocekten bocege aktararak girisdeki
gecide (merkez baglantisi) ulastirir. Magarada merkezle dogrudan baglanti yoktur.

Radyo modeli (ucuz 2.4 GHz / 802.15.4 sinifi, kucuk anten, yerde):
  - baglanti: d <= R0 * WALL_FACTOR^w  (w = aradaki duvar sayisi, gercek haritadan), w <= MAX_WALLS
  - paket kaybi (hop basina): P_LOSS0 + P_LOSS_WALL * w + mesafeyle artis
  - yol: gecide en yuksek basari olasilikli yol (Dijkstra, -log(1-p))
  - kapasite: her dugum en fazla CAP bayt/sn aktarir, gecit GW_CAP alir; asilirsa teslim orani cap/yuk
  - gecikme: hop basina HOP_LAT
Bocek basina veri hizi (sikistirilmis paketler, tahmini): tarama 90x2 B @ LIDAR_HZ, odometri 12 B @ ODOM_HZ,
jiroskop 6 B @ IMU_HZ, UWB 3 B/olcum @ 5 Hz.
"""
import heapq
import math
import os

import numpy as np

import uwb

R0 = float(os.environ.get('MESH_R0', 6.0))
WALL_FACTOR = float(os.environ.get('MESH_WALL_FACTOR', 0.55))
MAX_WALLS = int(os.environ.get('MESH_MAX_WALLS', 3))
P_LOSS0, P_LOSS_WALL = 0.03, 0.08
HOP_LAT = 0.02
CAP = float(os.environ.get('MESH_CAP', 12500.0))      # B/sn dugum basina (802.15.4 ~100 kb/s etkin)
GW_CAP = float(os.environ.get('MESH_GW_CAP', 25000.0))
GATEWAY = (0.20, 0.20)


def bug_rate():
    """bocek basina gonderilen veri [B/sn]. Merkezdeki MESH_SCAN_HZ / MESH_BUG_GYRO ayarlariyla ayni varsayimlar."""
    lidar = float(os.environ.get('LIDAR_HZ', 10))
    scan_hz = float(os.environ.get('MESH_SCAN_HZ', 2.5)) or lidar
    odom = float(os.environ.get('ODOM_HZ', 50))
    imu = float(os.environ.get('IMU_HZ', 50))
    if os.environ.get('MESH_BUG_GYRO', '1') == '1':
        gyro = 4 * odom          # birikmis yon odometri paketine eklenir (4 B)
    else:
        gyro = 6 * imu           # ham acisal hiz paketleri
    return (90 * 2 + 10) * min(scan_hz, lidar) + 12 * odom + gyro + 3 * 11 * 5 + 20


class MeshSim:
    def __init__(self, arena='arena'):
        self.walls = uwb.UwbSim([(0, 0)], arena=arena)    # duvar sayimi icin (gercek harita: simulasyon tarafi)
        self.rate = bug_rate()

    def link(self, a, b):
        d = math.hypot(a[0] - b[0], a[1] - b[1])
        if d > R0:
            return None
        w = self.walls.walls_between(a[0], a[1], b[0], b[1])
        if w > MAX_WALLS or d > R0 * WALL_FACTOR ** w:
            return None
        return min(0.95, P_LOSS0 + P_LOSS_WALL * w + 0.05 * (d / (R0 * WALL_FACTOR ** w)) ** 2)

    def state(self, P):
        """P: {ns: (x, y)} gercek konumlar -> {ns: dict(baglı, hop, p, gecikme, yol)}"""
        nodes = ['GW'] + list(P)
        pos = dict(P)
        pos['GW'] = GATEWAY
        adj = {n: [] for n in nodes}
        for i, a in enumerate(nodes):
            for b in nodes[i + 1:]:
                pl = self.link(pos[a], pos[b])
                if pl is not None:
                    c = -math.log(1 - pl)
                    adj[a].append((b, c))
                    adj[b].append((a, c))
        # gecitten Dijkstra (yol maliyeti = -log basari)
        dist, prev = {'GW': 0.0}, {}
        pq = [(0.0, 'GW')]
        while pq:
            d, u = heapq.heappop(pq)
            if d > dist.get(u, 1e18):
                continue
            for v, c in adj[u]:
                if d + c < dist.get(v, 1e18):
                    dist[v], prev[v] = d + c, u
                    heapq.heappush(pq, (d + c, v))
        out, load = {}, {n: 0.0 for n in nodes}
        for ns in P:
            if ns not in dist:
                out[ns] = dict(bagli=False, hop=-1, p=0.0, gecikme=None, yol=[])
                continue
            path, u = [], ns
            while u != 'GW':
                path.append(u)
                u = prev[u]
            for r in path[1:]:          # aktarici dugumler (kendi verisi haric)
                load[r] += self.rate
            load['GW'] += self.rate
            out[ns] = dict(bagli=True, hop=len(path), p=math.exp(-dist[ns]), gecikme=HOP_LAT * len(path), yol=path)
        # kapasite: yol uzerindeki en sikisik dugumun orani (kendi verisi + aktardigi)
        for ns, s in out.items():
            if not s['bagli']:
                continue
            f = min(1.0, GW_CAP / max(load['GW'], 1e-9))
            for r in s['yol']:
                tot = load[r] + self.rate
                f = min(f, CAP / tot)
            s['p'] *= f
            s['sikisiklik'] = round(1 - f, 3)
        for ns in out:
            out[ns]['aktarim_yuku_Bps'] = round(load.get(ns, 0.0))
        return out
