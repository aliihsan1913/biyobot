"""MERKEZ: UWB + jiroskop + teker ile konum, tek ortak dunya haritasi (SLAM YOK).

Bocekler yalnizca ham veri yollar: /odom (teker), /imu (jiroskop), /uwb (capa mesafeleri), /scan (LiDAR), /bump.
Merkez, bocek basina tools/uwb.py Tracker (EKF) ile konum kestirir ve tum taramalari TEK bir dunya (capa) cercevesi
izgarasina isler (log-odds). Ayni harita UWB'nin duvar arkasi (NLOS) olcumlerini duzeltmek icin geri kullanilir:
daha iyi konum -> daha iyi harita -> daha iyi NLOS duzeltmesi. Gercek konumu GORMEZ.

Katmanlar (hepsi kayitta ayri tutulur, degerlendirmede birlestirilir):
  L        : LiDAR log-odds
  trav     : bocek govdesinin gectigi hucreler (serbest alan kaniti, Adim 5)
  contact  : kacis refleksi anlari, govdenin 8.5 cm onu (engel kaniti, Adim 5b)

Yayinlar: /central/map (OccupancyGrid, frame 'world'), /biyobot_N/uwb_pose (PoseStamped)
Kayit:   <cikti>/central_track.csv, central_bumps.csv, central_maps/map_<t>.npz (her 10 sn + kapanista)
Kullanim: python3 central_mapper_node.py <cikti_klasoru> <yerlesim=ring8> biyobot_1 [...]
"""
import collections
import json
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from scipy.ndimage import label
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32MultiArray, Int32, String

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools'))
import uwb  # noqa: E402
import scanmatch  # noqa: E402  (tarama-harita eslestirmesi; replay ile ayni kod, gercek harita yuklemez)

RES, ORIG = uwb.RES, uwb.ORIG
N = int(os.environ.get('CENTRAL_N', 125))   # izgara hucre sayisi (125 = 6.25 m; buyuk magara 238). Yalniz boyut, icerik bilinmez
L_FREE, L_OCC, L_MIN, L_MAX = -0.4, 0.85, -4.0, 4.0
OCC_T, FREE_T = 0.85, -0.85
LIDAR_X = 0.04               # LiDAR govde merkezinin 4 cm onunde (URDF)
FOOT, AHEAD = 0.05, 0.085
SIG_POS_MAX, SIG_YAW_MAX = 0.30, math.radians(12)   # bundan belirsizse tarama haritaya islenmez
STEPS = np.arange(0.0, 3.0, RES / 2)
# Yanlis bos iyilestirmesi (tools/replay_map.py ile kayitli 50 bocek taramalari uzerinde secildi):
#  - tarama-harita eslestirmesi: UWB pozunu ortak haritaya +-10 cm / +-6 deg icinde oturt (yalniz haritaya isleme icin)
#  - bos isaretleme menzili 2 m (yon hatasi uzak noktalari daha cok kaydirir)
#  - carpma noktasinin 1.5 hucre gerisine kadar bos yazilmaz (duvar yuzeyi payi)
MATCH = os.environ.get('CENTRAL_MATCH', '1') == '1'
FREE_R = float(os.environ.get('CENTRAL_FREE_R', 2.0))
MARGIN = float(os.environ.get('CENTRAL_MARGIN', 1.5))
MATCH_P = dict(mwin=0.10, mang=6.0, msig=0.05, occ_t=0.85)
# Temas duzeltmeleri (tools/diag_contact.py tanisindan):
#  - ZUPT: taramalar degismiyorsa bocek hareketsiz -> teker bosa donse de yol sayilmaz
#    (engele dayanip itince tahmin 17 cm ileri kayiyordu; iki teker esit kaydigi icin jiroskop bunu yakalayamaz)
#  - bocek-bocek temasi: temas noktasinin BUG_R yakininda baska bocek varsa engel sayilmaz
#  - temas, sonradan uzerinden gecilse de silinmez (bocek 3 cm alcak molozun ustune tirmanabiliyor)
ZUPT = os.environ.get('CENTRAL_ZUPT', '1') == '1'
STATIC_EPS, STATIC_MAX_R, STATIC_WIN = 0.008, 2.9, 0.8   # kacis refleksiyle ayni olcut (combiner_node)
BUG_R = float(os.environ.get('CENTRAL_BUG_R', 0.15))
# Kurbaga sicramasi (capa rotasyonu): merkez bocegin bir kismini durdurup UWB capasi yapar; diger bocekler bu
# capalara olcum alir. Periyodik olarak girise en yakin (en arkadaki) capa serbest birakilir, giristen en uzaktaki
# iyi konumlu kasif yeni capa olur -> capa zinciri suruyle birlikte derine ilerler.
LEAPFROG = os.environ.get('LEAPFROG', '0') == '1'
ANCHOR_FRAC = float(os.environ.get('ANCHOR_FRAC', 0.25))   # boceklerin bu kadari capa
ROLE_PERIOD, ROLE_START, ANCHOR_MIN_T = 10.0, 15.0, 30.0   # sim-sn
ANCHOR_SPACING = 1.0      # yeni capa mevcut capalardan en az bu kadar uzak [m]
PROMOTE_SIG = 0.12        # capa olabilmek icin konum belirsizligi en fazla [m]
PEER_SIG_MAX = 0.20       # olcum alinacak capanin belirsizligi en fazla [m]
PEER_SIG_FLOOR = float(os.environ.get("PEER_SIG_FLOOR", 0.0))   # bocek-capa belirsizligi alt siniri [m]; 0.10 denendi (bigcave_B4): derinde kazanci yok etti
FRONT_FREE = int(os.environ.get('FRONT_FREE', 1))   # giristen en uzak bu kadar kasif capa yapilmaz (cephe ilerlesin)
# aday asamasi: once durdur (REMOTE), SETTLE_T sonra sert olcutla onayla ya da birak
CAND_SIG, CAND_OK = 0.25, 0.60     # aday olmak icin (gevsek)
SETTLE_T = 9.5                     # sim-sn (bir rol periyodu)
MAX_ADAY = 2
CHAIN_MAX = float(os.environ.get("CHAIN_MAX", 2.5))   # aday bir capaya en fazla bu kadar uzak (UWB komsu menzili)
EXTEND_ONLY = os.environ.get("EXTEND_ONLY", "0") == "1"   # zincir yalniz ileri; denendi (B5, 3 kosu): derinde hata BUYUDU, kapali
EXTEND_MIN = 0.5                   # aday en derin capadan en az bu kadar derin [m]
# Capa butunlugu (kenar filtreleme). Ilk denemede (cave_B) iki bocek 2+ m yanlis konumdayken sigma 0.07 m gosterdi,
# capa yapildi ve kendilerine olcum alan bocekleri de bozdu.
RANGE_LOG = os.environ.get('CENTRAL_RANGE_LOG', '0') == '1'   # ham UWB olcum kaydi (central_ranges.csv)
MESH = os.environ.get('MESH', '0') == '1'       # mesh ag emulatoru (mesh_sim_node.py ile)
MESH_QUEUE_S = float(os.environ.get('MESH_QUEUE_S', 60.0))   # baglantisiz bocek en fazla bu kadar sn veri saklar
MESH_BUG_GYRO = os.environ.get('MESH_BUG_GYRO', '1') == '1'  # jiroskop bocekte integre edilir (kayba dayanikli)
MESH_SCAN_HZ = float(os.environ.get('MESH_SCAN_HZ', 2.5))     # bocegin agdan tarama gonderme hizi (0 = hepsi)
HEALTH_N = 30             # butunluk icin en az bu kadar son olcum
PROMOTE_OK = float(os.environ.get('PROMOTE_OK', 0.80))   # capa olmak icin son olcumlerin kabul orani en az
ANCHOR_KEEP_OK = 0.60     # capa kalmak icin kendi olcumlerinin kabul orani en az
VOTE_N, VOTE_MIN, VOTE_REJECT = 40, 10, 0.40   # kullanicilarin bu capaya olcumlerinde ret orani > %40 -> birak


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def cell(x, y):
    return np.floor((y - ORIG) / RES).astype(int), np.floor((x - ORIG) / RES).astype(int)


class CentralMapper(Node):
    def __init__(self, out, layout, robots):
        super().__init__('central_mapper', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.out = out
        os.makedirs(f'{out}/central_maps', exist_ok=True)
        self.A = uwb.LAYOUTS[layout]
        self.L = np.zeros((N, N), np.float32)
        self.trav = np.zeros((N, N), bool)
        self.contact = np.zeros((N, N), bool)
        self.mapw = uwb.MapWalls(np.zeros((N, N), bool))
        self.use_map = os.environ.get('CENTRAL_NLOS_MAP', '1') == '1'
        self.trk, self.odom, self.gyaw, self.gprev, self.pose = {}, {}, {}, {}, {}
        self.scans = 0
        self.log, self.log_r, self.scan_meta = [], [], None
        self.F, self.matched = None, 0
        self.prev_scan, self.static, self.static_n = {}, {}, 0
        self.ns_idx = {ns: k for k, ns in enumerate(robots)}
        self.role = {ns: 'kasif' for ns in robots}
        self.role_t, self.peer_meas, self.mode_pub, self.votes = {}, {}, {}, {}
        self.ft = open(f'{out}/central_track.csv', 'w', buffering=1)
        self.ft.write('t,ns,ux,uy,uyaw,sig_pos,sig_yaw_deg\n')
        self.fb = open(f'{out}/central_bumps.csv', 'w', buffering=1)
        self.fb.write('t,ns,ux,uy,uyaw,tur\n')   # tur: engel | bocek (bocek-bocek temasi, haritaya yazilmaz)
        self.pose_pub = {}
        # mesh ag emulatoru (MESH=1): mesaj once bocekte kuyruga girer, bagliysa p olasilikla teslim edilir
        self.t_cap = None
        self.q = {ns: collections.deque() for ns in robots}
        self.mesh = {}
        self.mstat = {ns: dict(uretilen=0, teslim=0, kayip=0, eskidi=0, bagli_ornek=0, ornek=0, gecikme=[])
                      for ns in robots}
        self.mrng = np.random.default_rng(3)
        self.bug_g, self.bug_gprev, self.scan_sent = {}, {}, {}
        if MESH:
            self.create_subscription(String, '/mesh/state', self.on_mesh,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_timer(0.1, self.deliver)
        for ns in robots:
            self.trk[ns] = uwb.Tracker(self.A, self.mapw if self.use_map else None)
            self.pose_pub[ns] = self.create_publisher(PoseStamped, f'/{ns}/uwb_pose', 10)
            S = qos_profile_sensor_data
            g = self.gate
            self.create_subscription(Odometry, f'/{ns}/odom', g(ns, self.on_odom), S)
            self.create_subscription(Imu, f'/{ns}/imu', g(ns, self.on_imu), S)
            self.create_subscription(Float32MultiArray, f'/{ns}/uwb', g(ns, self.on_uwb), 10)
            self.create_subscription(LaserScan, f'/{ns}/scan', g(ns, self.on_scan), S)
            self.create_subscription(Int32, f'/{ns}/bump', g(ns, lambda ns, m: self.on_bump(ns)), 10)
            if LEAPFROG:
                self.create_subscription(Float32MultiArray, f'/{ns}/uwb_peer', g(ns, self.on_peer), 10)
                self.mode_pub[ns] = self.create_publisher(String, f'/{ns}/mode', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/central/map', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0, self.publish_map)
        self.create_timer(10.0, self.save)
        if RANGE_LOG:
            self.frg = open(f'{out}/central_ranges.csv', 'w', buffering=1 << 16)
            self.frg.write('t,ns,hedef,z,x,y,sig,rol,hx,hy,hsig,hrol\n')
        if LEAPFROG:
            self.fr = open(f'{out}/central_roles.csv', 'w', buffering=1)
            self.fr.write('t,ns,rol,x,y,neden\n')
            self.create_timer(ROLE_PERIOD, self.manage_roles)
        self.get_logger().info(f'merkez: {len(robots)} bocek, {layout}, NLOS haritali duzeltme={self.use_map}, '
                               f'kurbaga_sicramasi={LEAPFROG}')

    # --- capa / kurbaga sicramasi (KUMANDA katmani: merkez bocegi durdurur ya da serbest birakir; bocegin
    #     kendisi karar vermez, biyolojik titreme surer)
    def sig(self, ns):
        b = self.trk[ns].best
        return math.sqrt(b.P[0, 0] + b.P[1, 1]) if b is not None else 99.0

    def set_role(self, ns, role, why=''):
        if not self.connected(ns):     # komut agdan gider: bagli olmayan bocege rol verilemez
            return
        self.role[ns] = role
        self.role_t[ns] = self.now()
        self.votes.pop(ns, None)
        self.mode_pub[ns].publish(String(data='REMOTE' if role in ('capa', 'aday') else 'AUTONOMOUS'))
        p = self.pose.get(ns) or (float('nan'), float('nan'), 0)
        self.fr.write(f'{self.now():.1f},{ns},{role},{p[0]:.3f},{p[1]:.3f},{why}\n')

    def manage_roles(self):
        t = self.now()
        if t < ROLE_START:
            return
        fixed = np.array(self.A)
        entrance = fixed.mean(0)
        # 0) butunluk: kullanicilari tarafindan cok reddedilen ya da kendi olcumleri tutarsizlasan capa hemen birakilir
        for ns in [a for a, r in self.role.items() if r == 'capa']:
            v = self.votes.get(ns, ())
            if len(v) >= VOTE_MIN and sum(v) / len(v) < 1 - VOTE_REJECT:
                self.set_role(ns, 'kasif', 'kullanicilar_reddetti')
            elif not self.healthy(ns, ANCHOR_KEEP_OK):
                self.set_role(ns, 'kasif', 'kendi_olcumu_tutarsiz')
        # 0b) aday degerlendirmesi: bir rol periyodu durup (ZUPT + olcum birikimi) konumunu oturttu mu?
        for ns in [a for a, r in self.role.items() if r == 'aday']:
            if t - self.role_t[ns] < SETTLE_T:
                continue
            if self.sig(ns) <= PROMOTE_SIG and self.healthy(ns, PROMOTE_OK):
                self.set_role(ns, 'capa', 'aday_onaylandi')
            else:
                self.set_role(ns, 'kasif', 'aday_reddedildi')
        anchors = [ns for ns, r in self.role.items() if r == 'capa']
        n_aday = sum(1 for r in self.role.values() if r == 'aday')
        K = max(2, int(round(len(self.trk) * ANCHOR_FRAC)))
        # 1) en arkadaki (girise en yakin) eski capayi serbest birak -> one gecebilir (kurbaga sicramasi)
        if len(anchors) >= K:
            old = [ns for ns in anchors if t - self.role_t[ns] >= ANCHOR_MIN_T and self.pose.get(ns)]
            if old:
                rear = min(old, key=lambda ns: math.hypot(self.pose[ns][0] - entrance[0], self.pose[ns][1] - entrance[1]))
                self.set_role(rear, 'kasif', 'sicrama')
                anchors.remove(rear)
        # 2) aday sec: makul konumlu, mevcut capalardan uzak; zinciri uzatanlar (capaya 1-2.5 m) once, sonra en derin.
        #    Sert olcut (sigma < 12 cm, %80 tutarli) adayin DURUP oturmasindan SONRA uygulanir (0b): derinde hareket
        #    halindeki kimse sert olcutu gecemiyordu, zincir 4.7 m'de kaliyordu (bigcave_B2).
        if len(anchors) + n_aday < K and n_aday < MAX_ADAY:
            pts = [tuple(a) for a in fixed] + [self.pose[a][:2] for a in anchors if self.pose.get(a)]
            deep_anchor = max([math.hypot(self.pose[a][0] - entrance[0], self.pose[a][1] - entrance[1])
                               for a in anchors if self.pose.get(a)] or [0.0])
            cand = []
            for ns, r in self.role.items():
                p = self.pose.get(ns)
                if r != 'kasif' or p is None or self.sig(ns) > CAND_SIG:
                    continue
                if not self.healthy(ns, CAND_OK):
                    continue
                dmin = min(math.hypot(p[0] - q[0], p[1] - q[1]) for q in pts)
                if dmin < ANCHOR_SPACING:
                    continue
                depth = math.hypot(p[0] - entrance[0], p[1] - entrance[1])
                if EXTEND_ONLY:
                    # zinciri yalniz ILERI uzat: en derin capadan en az EXTEND_MIN derin ve bir capaya <= CHAIN_MAX
                    # (tekrar kosularinda zincir yana/sige capa koyup yerinde sayiyordu: 300 sn 2.7 m'de kaldi)
                    if depth < deep_anchor + EXTEND_MIN or dmin > CHAIN_MAX:
                        continue
                    cand.append((1, depth, ns))
                else:
                    cand.append((1 if dmin <= CHAIN_MAX else 0, depth, ns))
            # en ondeki FRONT_FREE kasif capa yapilmaz: buyuk magarada (bigcave_B) hep en ondeki durduruldu, cephe
            # 3.8 m'de kaldi (yalniz giris: 6.7 m). Capa, cephenin hemen arkasindan secilir.
            front = sorted(((math.hypot(self.pose[ns][0] - entrance[0], self.pose[ns][1] - entrance[1]), ns)
                            for ns, r in self.role.items() if r == 'kasif' and self.pose.get(ns)), reverse=True)
            skip = {ns for _, ns in front[:FRONT_FREE]}
            cand = [c for c in cand if c[2] not in skip]
            if cand:
                self.set_role(max(cand)[2], 'aday', 'aday_secildi')

    def on_peer(self, ns, m):
        d = list(m.data)
        self.peer_meas[ns] = [(int(d[i]), float(d[i + 1])) for i in range(0, len(d) - 1, 2)]

    def peers_for(self, ns):
        """yalnizca CAPA rolundeki, iyi konumlu boceklere olcumler kullanilir (capanin tahmini + belirsizligi).
        -> (olcumler, capa adlari)"""
        out, names = [], []
        for j, z in self.peer_meas.pop(ns, []):
            q = f'biyobot_{j}'
            if self.role.get(q) != 'capa' or self.pose.get(q) is None:
                continue
            s = self.sig(q)
            if s > PEER_SIG_MAX:
                continue
            s = max(s, PEER_SIG_FLOOR)   # capanin sigmasi asiri iyimser: sabit capalarla esit agirlik almasin
            out.append((self.pose[q][0], self.pose[q][1], s * s, z))
            names.append(q)
        return out, names

    def log_ranges(self, ns, meas):
        """ham UWB olcumleri (pose-graph offline denemesi icin): her olcum, o anki iki uc tahmini + belirsizlik + rol."""
        t = self.now()
        p, s, r = self.pose[ns], self.sig(ns), self.role.get(ns, 'kasif')
        for a, z in meas:
            ax, ay = self.A[a]
            self.frg.write(f'{t:.2f},{ns},F{a},{z:.4f},{p[0]:.4f},{p[1]:.4f},{s:.4f},{r},{ax:.4f},{ay:.4f},0,sabit\n')
        for j, z in self.peer_meas.get(ns, []):
            q = f'biyobot_{j}'
            pq = self.pose.get(q)
            if pq is None:
                continue
            self.frg.write(f'{t:.2f},{ns},{q},{z:.4f},{p[0]:.4f},{p[1]:.4f},{s:.4f},{r},'
                           f'{pq[0]:.4f},{pq[1]:.4f},{self.sig(q):.4f},{self.role.get(q, "kasif")}\n')

    def healthy(self, ns, need):
        n, ok = self.trk[ns].health()
        return n >= HEALTH_N and ok >= need

    def now(self):
        """gecikmeli teslimde mesajin URETILDIGI an (bocek olcum zamani), yoksa saat."""
        if self.t_cap is not None:
            return self.t_cap
        return self.get_clock().now().nanoseconds * 1e-9

    # --- mesh ag emulatoru
    def gate(self, ns, fn):
        if not MESH:
            return lambda m: fn(ns, m)

        if fn == self.on_imu and MESH_BUG_GYRO:
            # jiroskop BOCEKTE integre edilir; agdan tek tek acisal hiz degil, birikmis yon gider (odometri paketiyle).
            # Ilk mesh testinde (bigcave_AM) her kayip IMU paketi kayip donus demekti, yon kayiyordu.
            return lambda m: self.integrate_bug_gyro(ns, m)

        def rx(m):
            t = self.now()
            if fn == self.on_scan and MESH_SCAN_HZ > 0:        # bocek taramayi seyreltip gonderir (bant genisligi)
                if t - self.scan_sent.get(ns, -1e9) < 1.0 / MESH_SCAN_HZ - 1e-3:
                    return
                self.scan_sent[ns] = t
            snap = self.bug_g.get(ns) if fn == self.on_odom else None   # odometri paketi = teker + birikmis yon
            self.q[ns].append((t, fn, m, snap))
            self.mstat[ns]['uretilen'] += 1
        return rx

    def integrate_bug_gyro(self, ns, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if ns in self.bug_gprev and 0 < t - self.bug_gprev[ns] < 0.5:
            self.bug_g[ns] = self.bug_g.get(ns, 0.0) + m.angular_velocity.z * (t - self.bug_gprev[ns])
        self.bug_g.setdefault(ns, 0.0)
        self.bug_gprev[ns] = t

    def on_mesh(self, m):
        self.mesh = json.loads(m.data)

    def connected(self, ns):
        return (not MESH) or bool(self.mesh.get(ns, {}).get('bagli'))

    def deliver(self):
        tnow = self.now()
        for ns, q in self.q.items():
            st = self.mesh.get(ns, {})
            s = self.mstat[ns]
            s['ornek'] += 1
            if not st.get('bagli'):
                while q and tnow - q[0][0] > MESH_QUEUE_S:      # bocek bellegi sinirli: en eski veri atilir
                    q.popleft()
                    s['eskidi'] += 1
                continue
            s['bagli_ornek'] += 1
            p, lat = st.get('p', 0.0), st.get('gecikme', 0.0) or 0.0
            while q:
                t, fn, msg, snap = q.popleft()
                if self.mrng.random() >= p:
                    s['kayip'] += 1
                    continue
                s['teslim'] += 1
                if len(s['gecikme']) < 20000:
                    s['gecikme'].append(tnow - t + lat)
                self.t_cap = t
                try:
                    if snap is not None:
                        self.gyaw[ns] = snap            # paketle gelen birikmis jiroskop yonu
                    fn(ns, msg)
                finally:
                    self.t_cap = None

    def mesh_report(self):
        rep = {}
        allg = []
        for ns, s in self.mstat.items():
            g = s['gecikme']
            allg += g
            rep[ns] = dict(uretilen=s['uretilen'], teslim_yuzde=round(100 * s['teslim'] / max(s['uretilen'], 1), 1),
                           kayip=s['kayip'], eskidi=s['eskidi'],
                           bagli_zaman_yuzde=round(100 * s['bagli_ornek'] / max(s['ornek'], 1), 1),
                           gecikme_ortanca_sn=round(float(np.median(g)), 2) if g else None,
                           gecikme_p95_sn=round(float(np.percentile(g, 95)), 2) if g else None)
        u = sum(s['uretilen'] for s in self.mstat.values())
        t = sum(s['teslim'] for s in self.mstat.values())
        rep['_toplam'] = dict(teslim_yuzde=round(100 * t / max(u, 1), 1),
                              gecikme_ortanca_sn=round(float(np.median(allg)), 2) if allg else None,
                              gecikme_p95_sn=round(float(np.percentile(allg, 95)), 2) if allg else None,
                              bagli_zaman_yuzde=round(float(np.mean([r['bagli_zaman_yuzde'] for k, r in rep.items()
                                                                     if not k.startswith('_')])), 1))
        json.dump(rep, open(f'{self.out}/central_mesh.json', 'w'), indent=1, ensure_ascii=False)

    # --- ham veri
    def on_odom(self, ns, m):
        p = m.pose.pose
        self.odom[ns] = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_imu(self, ns, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if ns in self.gprev and 0 < t - self.gprev[ns] < 0.5:
            self.gyaw[ns] = self.gyaw.get(ns, 0.0) + m.angular_velocity.z * (t - self.gprev[ns])
        self.gyaw.setdefault(ns, 0.0)
        self.gprev[ns] = t

    def step(self, ns, meas, peers=()):
        if ns not in self.odom:
            return None
        ox, oy, oth = self.odom[ns]
        est = self.trk[ns].step(self.now(), ox, oy, oth, meas, self.gyaw.get(ns),
                                zupt=ZUPT and self.static.get(ns, False), peers=peers)
        self.pose[ns] = est
        return est

    def certain(self, ns):
        b = self.trk[ns].best
        if b is None:
            return False
        return math.sqrt(b.P[0, 0] + b.P[1, 1]) < SIG_POS_MAX and math.sqrt(b.P[2, 2]) < SIG_YAW_MAX

    def on_uwb(self, ns, m):
        d = list(m.data)
        meas = [(int(d[i]), float(d[i + 1])) for i in range(0, len(d) - 1, 2)]
        if RANGE_LOG and self.pose.get(ns) is not None:
            self.log_ranges(ns, meas)
        peers, names = self.peers_for(ns) if LEAPFROG else ((), [])
        est = self.step(ns, meas, peers)
        # kenar filtreleme: kullanicilar bir capanin olcumlerini reddediyorsa o capa suphelidir
        for q, ok in zip(names, self.trk[ns].peer_res):
            self.votes.setdefault(q, collections.deque(maxlen=VOTE_N)).append(ok)
        if est is None:
            return
        b = self.trk[ns].best
        self.ft.write(f'{self.now():.2f},{ns},{est[0]:.4f},{est[1]:.4f},{est[2]:.4f},'
                      f'{math.sqrt(b.P[0, 0] + b.P[1, 1]):.3f},{math.degrees(math.sqrt(b.P[2, 2])):.1f}\n')
        ps = PoseStamped()
        ps.header.frame_id = 'world'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = est[0], est[1]
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(est[2] / 2), math.cos(est[2] / 2)
        self.pose_pub[ns].publish(ps)
        # govde izi -> gecilebilirlik
        if self.certain(ns):
            i, j = cell(np.array([est[0]]), np.array([est[1]]))
            r = int(math.ceil(FOOT / RES)) + 1
            for di in range(-r, r + 1):
                for dj in range(-r, r + 1):
                    ii, jj = i[0] + di, j[0] + dj
                    if 0 <= ii < N and 0 <= jj < N:
                        cx, cy = ORIG + (jj + 0.5) * RES, ORIG + (ii + 0.5) * RES
                        if math.hypot(cx - est[0], cy - est[1]) <= FOOT:
                            self.trav[ii, jj] = True

    def on_scan(self, ns, m):
        # hareketsizlik: ~1 sn once alinan taramayla isinlar degismemisse bocek yerinde (teker bosa donuyor olabilir).
        # Ardisik taramalar (0.1-0.2 sn) yetmiyor: duvara paralel yavas giden bocekte isinlar az degisir (ilk denemede
        # ZUPT taramalarin %49'unda tetiklendi, bocekler gercekte zamanin %25'inde hareketsizdi).
        r0 = np.array(m.ranges, np.float32)
        ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        buf = self.prev_scan.setdefault(ns, [])
        buf.append((ts, r0))
        while len(buf) > 2 and buf[1][0] <= ts - STATIC_WIN:
            buf.pop(0)
        st = False
        if buf[0][0] <= ts - STATIC_WIN and len(buf[0][1]) == len(r0):
            p = buf[0][1]
            v = np.isfinite(r0) & np.isfinite(p) & (r0 < STATIC_MAX_R) & (p < STATIC_MAX_R)
            st = bool(v.sum() >= 10 and np.median(np.abs(r0[v] - p[v])) < STATIC_EPS)
        self.static[ns] = st
        self.static_n += st
        est = self.step(ns, [])          # yalnizca tahmin (son UWB'den beri teker + jiroskop)
        if est is None or not self.certain(ns):
            return
        x, y, th = est
        r = np.array(m.ranges, np.float32)
        hit = np.isfinite(r) & (r < m.range_max - 0.01) & (r > m.range_min)
        ux, uy, uth = x, y, th                 # kayit icin UWB pozu (eslestirme oncesi)
        if MATCH:
            if self.scans % 100 == 0:
                self.F = scanmatch.field(self.L, MATCH_P)
            x, y, th, ch = scanmatch.refine(self.F, x, y, th, np.nan_to_num(r, posinf=99.0), hit,
                                             m.angle_min, m.angle_increment, MATCH_P)
            self.matched += ch
        ang = th + m.angle_min + np.arange(len(r)) * m.angle_increment
        ox, oy = x + LIDAR_X * math.cos(th), y + LIDAR_X * math.sin(th)
        rf = np.where(hit, r, m.range_max)
        rf = np.minimum(np.where(np.isfinite(rf), rf, m.range_max), FREE_R)
        c, s = np.cos(ang), np.sin(ang)
        px = ox + STEPS[None, :] * c[:, None]
        py = oy + STEPS[None, :] * s[:, None]
        free = STEPS[None, :] < (rf[:, None] - RES * MARGIN)
        fi, fj = cell(px[free], py[free])
        ok = (fi >= 0) & (fi < N) & (fj >= 0) & (fj < N)
        fidx = np.unique(fi[ok] * N + fj[ok])
        hi, hj = cell(ox + r[hit] * c[hit], oy + r[hit] * s[hit])
        ok = (hi >= 0) & (hi < N) & (hj >= 0) & (hj < N)
        hidx = np.unique(hi[ok] * N + hj[ok])
        fidx = np.setdiff1d(fidx, hidx)
        Lf = self.L.ravel()
        Lf[fidx] += L_FREE
        Lf[hidx] += L_OCC
        np.clip(self.L, L_MIN, L_MAX, out=self.L)
        self.scans += 1
        # tarama kaydi: harita parametrelerini offline denemek icin (tools/replay_map.py)
        b = self.trk[ns].best
        self.log.append((self.now(), self.ns_idx[ns], ux, uy, uth,
                         math.sqrt(b.P[0, 0] + b.P[1, 1]), math.sqrt(b.P[2, 2])))
        self.log_r.append(np.nan_to_num(r, posinf=99.0).astype(np.float16))
        self.scan_meta = (m.angle_min, m.angle_increment, m.range_min, m.range_max)

    def on_bump(self, ns):
        est = self.pose.get(ns)
        if est is None:
            return
        cx, cy = est[0] + AHEAD * math.cos(est[2]), est[1] + AHEAD * math.sin(est[2])
        # bocek-bocek temasi mi? merkez tum boceklerin konumunu biliyor
        other = any(o is not None and k != ns and math.hypot(o[0] - cx, o[1] - cy) < BUG_R
                    for k, o in self.pose.items())
        kind = 'bocek' if other else 'engel'
        self.fb.write(f'{self.now():.2f},{ns},{est[0]:.4f},{est[1]:.4f},{est[2]:.4f},{kind}\n')
        if self.certain(ns) and not other:
            i, j = cell(np.array([cx]), np.array([cy]))
            if 0 <= i[0] < N and 0 <= j[0] < N:
                self.contact[i[0], j[0]] = True

    # --- harita
    def grid(self):
        g = np.full((N, N), -1, np.int8)
        g[self.L < FREE_T] = 0
        g[self.trav] = 0
        g[(self.L > OCC_T) & ~self.trav] = 100
        g[self.contact] = 100          # temas gecilse de kalir (alcak, tirmanilabilir engel)
        return g

    def publish_map(self):
        occ = (self.L > OCC_T) & ~self.trav
        lab, _ = label(occ)
        occ &= np.bincount(lab.ravel())[lab] >= 3
        self.mapw.occ = occ                      # NLOS duzeltmesi canli haritayi kullanir
        m = OccupancyGrid()
        m.header.frame_id = 'world'
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = RES
        m.info.width = m.info.height = N
        m.info.origin.position.x = m.info.origin.position.y = ORIG
        m.info.origin.orientation.w = 1.0
        m.data = self.grid().ravel().tolist()
        self.map_pub.publish(m)

    def save(self, tag=None):
        t = self.now()
        np.savez_compressed(f'{self.out}/central_maps/map_{tag or f"{t:08.1f}"}.npz', L=self.L, trav=self.trav,
                            contact=self.contact, t=t, scans=self.scans, matched=self.matched, static=self.static_n, res=RES, orig=ORIG)
        if self.log and (tag == 'final' or int(t) % 30 < 10):
            np.savez_compressed(f'{self.out}/central_scans.npz', pose=np.array(self.log),
                                ranges=np.array(self.log_r), meta=np.array(self.scan_meta))


def main():
    rclpy.init()
    out, layout = sys.argv[1], sys.argv[2]
    node = CentralMapper(out, layout, sys.argv[3:])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save('final')
        node.ft.close()
        node.fb.close()
        if RANGE_LOG:
            node.frg.close()
        if MESH:
            node.mesh_report()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
