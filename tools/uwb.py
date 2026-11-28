#!/usr/bin/env python3
"""Faz 2 / adim 1: UWB mutlak konumlandirma (sabit capalar).

Iki ayri parca, birbirine karismaz:
  UwbSim  : SENSOR SIMULASYONU. Gercek konumu (Gazebo) kullanir ve gurultulu mesafe uretir:
            gorus hatti (LOS) σ=5 cm; araya duvar girerse (NLOS) her duvar icin pozitif sapma + ek gurultu,
            4'ten fazla duvarda sinyal yok; %2 aykiri (yansima) olcum. Ucuz UWB modulu (DW1000 sinifi) gibi.
  Tracker : MERKEZ TAHMINCI (bocek basina EKF). Yalnizca enkoder odometrisi + UWB mesafelerini gorur.
            Gercek konumu ve hangi olcumun NLOS oldugunu BILMEZ. Kotu olcumleri kendisi ayiklar
            (innovation kapisi = kenar filtrelemenin ilk hali). Baslangic yonu bilinmez: 8 yon hipotezi,
            bocek biraz yuruyunce en tutarlisi secilir.
"""
import collections
import math
import os

import numpy as np

WS = os.path.expanduser(os.environ.get('BIYOBOT_WS', '~/biyobot_ws') + '')
RES, ORIG = 0.05, -0.10
ANCHOR_Z, TAG_Z = 0.25, 0.03          # capa direk ustunde, etiket bocegin sirtinda
DZ = ANCHOR_Z - TAG_Z

# Capa yerlesimleri (dunya koordinati, arena 0..5.85 m). Capalar dis duvarin ustunde.
LAYOUTS = {
    'ring8': [(-0.05, -0.05), (2.925, -0.05), (5.90, -0.05), (5.90, 2.925),
              (5.90, 5.90), (2.925, 5.90), (-0.05, 5.90), (-0.05, 2.925)],
    'corner4': [(-0.05, -0.05), (5.90, -0.05), (5.90, 5.90), (-0.05, 5.90)],
    'entrance3': [(-0.05, -0.05), (2.925, -0.05), (5.90, -0.05)],   # magara girisi gibi: hepsi tek kenarda
    # magara senaryosu: sabit capa YALNIZCA girista (sol alt kose); derine capa/kurbaga sicramasiyla gidilir
    'cave3': [(-0.05, -0.05), (1.30, -0.05), (-0.05, 1.30)],
    # labirentin icinde, hucre merkezlerinde 9 capa (capa/kurbaga sicramasi ile bocek-capalarin yaklasik hali)
    'inner9': [(0.325 + 0.65 * i, 0.325 + 0.65 * j) for j in (1, 4, 7) for i in (1, 4, 7)],
}

# --- sensor modeli parametreleri (simulasyon tarafi). Kontrol deneyleri icin ortamdan degistirilebilir.
SIG_LOS = float(os.environ.get('UWB_SIG_LOS', 0.05))
NLOS_BIAS_MEAN = float(os.environ.get('UWB_NLOS_BIAS', 0.12))  # duvar basina ustel pozitif sapma ort. [m]
NLOS_SIG = float(os.environ.get('UWB_NLOS_SIG', 0.05))         # duvar basina ek gurultu
MAX_WALLS = int(os.environ.get('UWB_MAX_WALLS', 4))
P_OUTLIER = 0.02
MAX_RANGE = 15.0
PEER_MAX = float(os.environ.get('UWB_PEER_MAX', 3.0))   # bocek-bocek olcumu: bu mesafeden yakin komsular

# --- tahminci parametreleri (merkez tarafi; sensorun ic yapisini bilmez)
SIG_MEAS = 0.10
GATE = 9.0                # NIS > 9 (3 sigma) olcum reddedilir
T_SELECT, D_SELECT = 10.0, 0.5   # yon hipotezi secimi: >= 10 sn ve >= 0.5 m yol
YAW_PER_M = float(os.environ.get('UWB_YAW_PER_M', 0.30))   # (eskisi 0.10)
LOCK_YAW_DEG = float(os.environ.get('UWB_LOCK_YAW_DEG', 45))
INIT_RMS_MAX = 0.5        # ilk konum (trilaterasyon) artik rms bundan buyukse baslatma
LOST_OK = 0.35            # son 60 olcumun kabul orani bunun altindaysa bocek 'kayip': sifirla, yeniden bul
# kayma tespiti (jiroskop varsa): teker-jiroskop donus farki SLIP_FULL rad'a ulasinca teker yolu gurultusu
# yolun SLIP_GAIN kati kadar buyur (0 = kapali)
SLIP_GAIN = float(os.environ.get('UWB_SLIP_GAIN', 1.5))   # tests/run_uwb_slip.sh: 0 / 0.6 / 1.5 denendi
SLIP_FULL = math.radians(float(os.environ.get('UWB_SLIP_FULL_DEG', 3.0)))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class UwbSim:
    """Gercek konumdan gurultulu UWB mesafesi uretir (yalnizca simulasyon/degerlendirme tarafi)."""

    def __init__(self, anchors, seed=1, arena='arena'):
        self.A = np.array(anchors, float)
        self.occ = np.load(f'{WS}/worlds/{arena}_gt.npy') == 1   # [y, x]; alcak moloz yok (arena)
        self.rng = np.random.default_rng(seed)

    def walls_between(self, x, y, ax, ay):
        L = math.hypot(ax - x, ay - y)
        k = max(int(L / 0.02), 2)
        s = np.linspace(0, 1, k)
        px, py = x + (ax - x) * s, y + (ay - y) * s
        keep = np.hypot(px - ax, py - ay) > 0.2          # capanin oturdugu dis duvar sayilmaz
        i = np.clip(((py - ORIG) / RES).astype(int), 0, self.occ.shape[0] - 1)
        j = np.clip(((px - ORIG) / RES).astype(int), 0, self.occ.shape[1] - 1)
        o = self.occ[i, j] & keep
        return int(np.sum(o[1:] & ~o[:-1]) + (1 if o[0] else 0))

    def range_between(self, x, y, ax, ay, dz):
        """tek UWB mesafesi (ayni gurultu modeli). None = sinyal yok. -> (mesafe, duvar_sayisi)"""
        d = math.sqrt((ax - x) ** 2 + (ay - y) ** 2 + dz ** 2)
        if d > MAX_RANGE:
            return None, 0
        w = self.walls_between(x, y, ax, ay)
        if w > MAX_WALLS:
            return None, w
        r = d + self.rng.normal(0, math.sqrt(SIG_LOS ** 2 + w * NLOS_SIG ** 2))
        if w:
            r += self.rng.exponential(NLOS_BIAS_MEAN, w).sum()
        if self.rng.random() < P_OUTLIER:
            r += self.rng.uniform(0.5, 3.0)
        return r, w

    def measure_peers(self, i, P, k=8, max_d=PEER_MAX):
        """bocek-bocek UWB (iki etiket, ayni yukseklik): i'nin en yakin k komsusuna mesafe. P: {no: (x, y)}"""
        x, y = P[i]
        near = sorted(((math.hypot(q[0] - x, q[1] - y), j) for j, q in P.items() if j != i))
        out = []
        for dd, j in near[:k]:
            if dd > max_d:
                break
            r, _ = self.range_between(x, y, P[j][0], P[j][1], 0.0)
            if r is not None:
                out.append((j, r))
        return out

    def measure(self, x, y):
        """-> [(capa_no, mesafe)], ayrica tani icin NLOS duvar sayilari."""
        out, nl = [], []
        for a, (ax, ay) in enumerate(self.A):
            d = math.sqrt((ax - x) ** 2 + (ay - y) ** 2 + DZ ** 2)
            if d > MAX_RANGE:
                continue
            w = self.walls_between(x, y, ax, ay)
            if w > MAX_WALLS:
                continue
            r = d + self.rng.normal(0, math.sqrt(SIG_LOS ** 2 + w * NLOS_SIG ** 2))
            if w:
                r += self.rng.exponential(NLOS_BIAS_MEAN, w).sum()
            if self.rng.random() < P_OUTLIER:
                r += self.rng.uniform(0.5, 3.0)
            out.append((a, r))
            nl.append(w)
        return out, nl


# --- haritali NLOS duzeltmesi (merkez tarafi): merkez KENDI haritasina bakip bocek-capa hattinda kac duvar
# oldugunu sayar, beklenen sapmayi cikarir ve o olcume daha az guvenir. Duvar basina sapma ortalamasi bir kez
# kalibre edilen malzeme sabiti (gercekte: bilinen bir duvarin arkasindan olcum alip olcmek).
BIAS_EST = float(os.environ.get('UWB_BIAS_EST', 0.12))
SIG_WALL_EST = math.hypot(0.05, BIAS_EST)


class MapWalls:
    """Merkezin haritasindan (dolu=True, [y,x], ORIG/RES) hat uzerindeki duvar sayisi."""

    def __init__(self, occ):
        self.occ = occ

    walls_between = UwbSim.walls_between


class Ekf:
    def __init__(self, x, y, th, P):
        self.x = np.array([x, y, th], float)
        self.P = P.copy()
        self.cost = 0.0
        self.bad_steps = 0
        self.res, self.peer_res = [], []

    def predict(self, dxb, dyb, dth, gyro=False, slip=0.0):
        """slip: teker ile jiroskop donus farki [rad] bu adimda. Fark buyukse teker kayiyor -> teker yoluna az guven."""
        th = self.x[2]
        c, s = math.cos(th), math.sin(th)
        F = np.eye(3)
        F[0, 2] = -s * dxb - c * dyb
        F[1, 2] = c * dxb - s * dyb
        self.x[0] += c * dxb - s * dyb
        self.x[1] += s * dxb + c * dyb
        self.x[2] = wrap(th + dth)
        d = math.hypot(dxb, dyb)
        st = 0.002 + 0.08 * d + SLIP_GAIN * d * min(1.0, abs(slip) / SLIP_FULL)
        # yon gurultusu: teker kaymasi (alcak molozda takilma) yonu bozar; metre basina ~YAW_PER_M rad
        sth = 0.003 + 0.12 * abs(dth) + YAW_PER_M * d
        if gyro:   # yon jiroskoptan: teker kaymasindan bagimsiz; kalan hata gurultu + yavas sapma
            sth = 0.002 + 0.02 * abs(dth) + 0.02 * d
        Q = np.diag([st ** 2, st ** 2, sth ** 2])
        self.P = F @ self.P @ F.T + Q

    def update(self, a, z, mapw=None, dz=DZ, extra=0.0):
        """a: capa konumu; dz: yukseklik farki (sabit capa 0.22 m, bocek-capa 0); extra: capanin kendi konum
        belirsizligi (bocek-capada > 0) olcum gurultusune eklenir."""
        dx, dy = self.x[0] - a[0], self.x[1] - a[1]
        h = math.sqrt(dx * dx + dy * dy + dz * dz)
        H = np.array([dx / h, dy / h, 0.0])
        var = SIG_MEAS ** 2 + extra
        if mapw is not None:
            w = mapw.walls_between(self.x[0], self.x[1], a[0], a[1])
            z = z - w * BIAS_EST
            var += w * SIG_WALL_EST ** 2
        S = H @ self.P @ H + var
        v = z - h
        nis = v * v / S
        if nis > GATE:
            self.cost += GATE
            return False
        K = self.P @ H / S
        self.x += K * v
        self.x[2] = wrap(self.x[2])
        self.P = (np.eye(3) - np.outer(K, H)) @ self.P
        self.P = 0.5 * (self.P + self.P.T)
        self.cost += nis
        return True

    def step_updates(self, A, meas, mapw=None, peers=()):
        acc = rej = 0
        if not meas and not peers:   # yalnizca tahmin adimi (canli merkezde tarama gelince): kilitlenme sayacina dokunma
            return 0, 0
        src = [(A[a], z, DZ, 0.0) for a, z in meas] + [((qx, qy), z, 0.0, vq) for qx, qy, vq, z in peers]
        self.res = []
        for a, z, dz, extra in src:
            ok = self.update(a, z, mapw, dz, extra)
            self.res.append(ok)
            if ok:
                acc += 1
            else:
                rej += 1
        self.peer_res = self.res[len(meas):]     # bocek-capa olcumlerinin kabul/ret sonucu (capa butunlugu icin)
        # kilitlenme korumasi: olcumlerin cogu art arda reddediliyorsa (or. teker bosa donuyor,
        # odometri yalan soyluyor) konum belirsizligini buyut ki UWB tekrar kabul edilsin
        self.bad_steps = self.bad_steps + 1 if (rej >= 2 and rej > acc) else 0
        if self.bad_steps >= 3:
            # konum VE yon belirsizligini birlikte buyut (yalniz konumu acmak yanlis yonu kalici yapiyordu)
            P = np.zeros((3, 3))
            P[:2, :2] = np.maximum(self.P[:2, :2], np.eye(2) * 0.25 ** 2)
            P[2, 2] = max(self.P[2, 2], math.radians(LOCK_YAW_DEG) ** 2)
            self.P = P
            self.bad_steps = 0
        return acc, rej


def _gn(pts, x0):
    p = np.array(x0, float)
    r = np.zeros(len(pts))
    for _ in range(30):
        J, r = [], []
        for ax, ay, dz, z in pts:
            dx, dy = p[0] - ax, p[1] - ay
            h = max(math.sqrt(dx * dx + dy * dy + dz * dz), 1e-6)
            J.append([dx / h, dy / h])
            r.append(z - h)
        J, r = np.array(J), np.array(r)
        dp = np.linalg.lstsq(J, r, rcond=None)[0]
        p += dp
        if np.hypot(*dp) < 1e-4:
            break
    return p, float(np.sqrt(np.mean(np.asarray(r) ** 2)))


def trilaterate(A, meas, x0=(2.925, 2.925), peers=()):
    """cok baslangicli Gauss-Newton: duvar arkasi sapmali mesafelerde tek baslangic yanlis yerel minimuma
    dusebiliyor (cave_B3'te bir bocek capa hattinin aynasina, arena disina basladi). -> (konum, rms artik)"""
    pts = [(A[a][0], A[a][1], DZ, z) for a, z in meas] + [(qx, qy, 0.0, z) for qx, qy, _, z in peers]
    c = np.mean([(q[0], q[1]) for q in pts], 0)
    starts = [x0, tuple(c)] + [(c[0] + 1.5 * math.cos(k * math.pi / 4), c[1] + 1.5 * math.sin(k * math.pi / 4))
                               for k in range(8)]
    return min((_gn(pts, s) for s in starts), key=lambda pr: pr[1])


class Tracker:
    """Bocek basina merkez tahminci: enkoder odometrisi + UWB. Gercek konumu gormez."""

    def __init__(self, anchors, mapw=None):
        self.A = np.array(anchors, float)
        self.mapw = mapw
        self.hyp, self.best = None, None
        self.prev = self.prev_g = None
        self.t0, self.path = None, 0.0
        self.acc = self.rej = 0
        self.hist = collections.deque(maxlen=60)   # son olcumlerin kabul/ret gecmisi (butunluk)
        self.peer_res = []
        self.resets = 0

    def health(self):
        """(olcum sayisi, kabul orani) son ~60 olcumde. Kendi sigma'sindan bagimsiz tutarlilik gostergesi:
        EKF asiri ozguvenli olabilir (yanlis konumda kucuk sigma), ret orani bunu yakalar."""
        n = len(self.hist)
        return n, (sum(self.hist) / n if n else 0.0)

    def step(self, t, ox, oy, oth, meas, gth=None, zupt=False, peers=()):
        """peers: [(qx, qy, var_q, mesafe)] bocek-capalara olcumler (capanin merkez tahmini + belirsizligi)."""
        """gth: jiroskop yon integrali (varsa yon degisimi tekerden degil jiroskoptan alinir).
        zupt: bocek hareketsiz (LiDAR taramasi degismiyor) -> teker ne derse desin yol 0 (sifir hiz guncellemesi)."""
        if self.prev is not None:
            px, py, pth = self.prev
            c, s = math.cos(-pth), math.sin(-pth)
            dxb = c * (ox - px) - s * (oy - py)       # govde cercevesinde teker yolu
            dyb = s * (ox - px) + c * (oy - py)
            if zupt:
                dxb = dyb = 0.0
            use_g = gth is not None and self.prev_g is not None
            dth = wrap(gth - self.prev_g) if use_g else wrap(oth - pth)
            slip = wrap(oth - pth) - dth if use_g else 0.0
            self.path += math.hypot(dxb, dyb)
            for e in self.active():
                e.predict(dxb, dyb, dth, use_g, slip)
        self.prev = (ox, oy, oth)
        self.prev_g = gth
        if not self.active():
            if len(meas) + len(peers) >= 3:
                p, rms = trilaterate(self.A, meas, peers=peers)
                if rms > INIT_RMS_MAX:     # tutarsiz cozum: bir sonraki olcum setini bekle
                    return None
                P0 = np.diag([0.25 ** 2, 0.25 ** 2, (math.pi / 8) ** 2])
                self.hyp = [Ekf(p[0], p[1], wrap(k * math.pi / 4), P0) for k in range(8)]
                self.t0, self.path = t, 0.0
            return None
        self.peer_res = []
        for e in self.active():
            a, r = e.step_updates(self.A, meas, self.mapw, peers)
            if e is self.best:
                self.acc += a
                self.rej += r
                if meas or peers:
                    self.hist.extend(e.res)
                    self.peer_res = list(e.peer_res)
        if self.hyp is not None and t - self.t0 >= T_SELECT and self.path >= D_SELECT:
            self.best = min(self.hyp, key=lambda e: e.cost)
            self.hyp = None
        # kaybolma tespiti: olcumlerin cogu uzun suredir reddediliyorsa tahmini sifirla, bastan konum bul
        n, ok = self.health()
        if self.best is not None and n >= self.hist.maxlen and ok < LOST_OK:
            self.best, self.hyp = None, None
            self.hist.clear()
            self.resets += 1
            return None
        return tuple(self.best.x) if self.best is not None else None

    def active(self):
        return [self.best] if self.best is not None else (self.hyp or [])
