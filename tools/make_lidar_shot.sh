#!/bin/bash
# Kahraman gorseli: Gazebo render'i (kamera sensoru) + bocegin GERCEK bir LiDAR taramasinin isinlari.
# Gazebo'nun kendi isin gorsellestirmesi yalniz GUI'de cizilir; burada isinlar, kayitli bir simulasyon kosusundaki
# gercek tarama (central_scans.npz) ve o anki GERCEK konumla (track.csv) ince cizgiler olarak sahneye eklenir.
# Kullanim: tools/make_lidar_shot.sh [kosu=evidence/10_uwb/central_low5b] [dunya=worlds/arena_low.world]
# Ortam secenekleri: OUT=dosya.png (evidence/ altinda), ALLBUGS=1 (o andaki TUM bocekler gercek konumlarinda),
#   PICK=deep (giristen uzak bocegin taramasini sec), CAM_D / CAM_H / CAM_AHEAD (kamera mesafesi, yuksekligi, bakis noktasi)
# Cikti: evidence/lidar_bug.png (varsayilan)
WS=${BIYOBOT_WS:-$HOME/biyobot_ws}
RUN=${1:-$WS/evidence/10_uwb/central_low5b}
WORLD=${2:-$WS/worlds/arena_low.world}
T=/tmp/biobot_shot; rm -rf $T; mkdir -p $T/img
source "$WS/env.sh"
python3 "$WS/tools/make_urdf.py" shotbug $T >/dev/null
gz sdf -p $T/shotbug.urdf > $T/bug.sdf 2>/dev/null
python3 - $T/bug.sdf "$RUN" "$WORLD" $T/shot.world $T/img <<'EOF'
import csv, math, os, re, sys
import numpy as np
bug, run, world, out, img = sys.argv[1:]
ALL = os.environ.get('ALLBUGS', '0') == '1'
DEEP = os.environ.get('PICK', '') == 'deep'
d = np.load(f'{run}/central_scans.npz')
pose, R = d['pose'], d['ranges'].astype(float)
amin, ainc, rmin, rmax = d['meta']
robots = sorted({r['ns'] for r in csv.DictReader(open(f'{run}/track.csv'))}, key=lambda s: int(s.split('_')[1]))
gt = {}
for r in csv.DictReader(open(f'{run}/track.csv')):
    gt.setdefault(r['ns'], []).append((float(r['t']), float(r['x']), float(r['y']), float(r['yaw'])))
gt = {k: np.array(v) for k, v in gt.items()}
def at(ns, t):
    G = gt[ns]; k = int(np.argmin(abs(G[:, 0] - t))); return G[k] if abs(G[k, 0] - t) < 0.15 else None
# tarama secimi: baska bocek 3.2 m icinde yok, cok isin carpiyor, carpma mesafeleri cesitli
best, bs = None, -1
for k in range(0, len(pose), 7):
    t, idx = pose[k, 0], int(pose[k, 1])
    ns = robots[idx] if idx < len(robots) else None
    g = at(ns, t) if ns else None
    if g is None or t < float(os.environ.get('T_MIN', 30)) or t > float(os.environ.get('T_MAX', 1e9)):
        continue
    # tek bocekli sahnede baska bocege carpan isin havada biterdi: o yuzden komsusuz tarama (ALLBUGS'ta gerek yok)
    if not ALL and any((o := at(q, t)) is not None and math.hypot(o[1] - g[1], o[2] - g[2]) < 3.2 for q in robots if q != ns):
        continue
    r = R[k]; hit = (r < rmax - 0.01) & (r > rmin)
    score = hit.sum() + 25 * np.std(np.where(hit, r, 0)) + (30 * math.hypot(g[1], g[2]) if DEEP else 0)
    if score > bs:
        bs, best = score, (k, g)
k, g = best
t, x, y, yaw = g
r = R[k]
print(f'secilen tarama: t={t:.1f} sn, bocek konumu ({x:.2f}, {y:.2f}), carpan isin {int(((r < rmax - 0.01) & (r > rmin)).sum())}/{len(r)}')
m = open(bug).read()
m = re.sub(r'<plugin[^>]*>.*?</plugin>', '', m, flags=re.S)
body = re.search(r'(<model.*</model>)', m, re.S).group(1)
def place(name, px, py, pyaw):
    return re.sub(r'<model name=[\'"][^\'"]*[\'"]>', f'<model name="{name}"><static>true</static><pose>{px} {py} 0 0 0 {pyaw}</pose>', body, count=1)
model = place('bug', x, y, yaw)
if ALL:   # ayni andaki diger bocekler, gercek konumlarinda
    others = [(q, at(q, t)) for q in robots]
    others = [(q, o) for q, o in others if o is not None and math.hypot(o[1] - x, o[2] - y) > 0.05]
    model += '\n'.join(place(f'bug_{q}', o[1], o[2], o[3]) for q, o in others)
    print(f'sahnede {len(others) + 1} bocek')
# isinlar: LiDAR merkezinden (govde merkezinin 4 cm onu, yerden 4.5 cm) carptigi noktaya
ox, oy, oz = x + 0.04 * math.cos(yaw), y + 0.04 * math.sin(yaw), 0.045
links = []
for i, ri in enumerate(r):
    hit = rmin < ri < rmax - 0.01
    L = ri if hit else rmax
    a = yaw + amin + i * ainc
    cx, cy = ox + 0.5 * L * math.cos(a), oy + 0.5 * L * math.sin(a)
    col = '1 0.15 0.1 1' if hit else '1 0.75 0.2 1'
    tr = 0.15 if hit else 0.6
    links.append(f'''<link name="ray{i}"><pose>{cx:.4f} {cy:.4f} {oz} 0 0 {a:.4f}</pose>
      <visual name="v"><transparency>{tr}</transparency><cast_shadows>false</cast_shadows>
        <geometry><box><size>{L:.4f} 0.004 0.004</size></box></geometry>
        <material><ambient>{col}</ambient><diffuse>{col}</diffuse><emissive>{col}</emissive></material></visual></link>''')
    if hit:
        hx, hy = ox + ri * math.cos(a), oy + ri * math.sin(a)
        links.append(f'''<link name="hit{i}"><pose>{hx:.4f} {hy:.4f} {oz} 0 0 0</pose>
      <visual name="v"><cast_shadows>false</cast_shadows><geometry><sphere><radius>0.012</radius></sphere></geometry>
        <material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse><emissive>1 0 0 1</emissive></material></visual></link>''')
rays = '<model name="lidar_rays"><static>true</static>' + ''.join(links) + '</model>'
dd, h = float(os.environ.get('CAM_D', 1.25)), float(os.environ.get('CAM_H', 1.35))
ahead = float(os.environ.get('CAM_AHEAD', 0.9))
cx, cy = x - dd * math.cos(yaw), y - dd * math.sin(yaw)
pitch = math.atan2(h, dd + ahead)
cyaw = yaw
if os.environ.get('CAM_LOOK'):   # sabit kamera: CAM_POS="x y z" konumundan CAM_LOOK="x y" noktasina bakar
    cx, cy, h = map(float, os.environ['CAM_POS'].split())
    lx, ly = map(float, os.environ['CAM_LOOK'].split())
    cyaw = math.atan2(ly - cy, lx - cx)
    pitch = math.atan2(h, math.hypot(lx - cx, ly - cy))
cam = f'''<model name="shot_cam"><static>true</static><pose>{cx:.3f} {cy:.3f} {h} 0 {pitch:.3f} {cyaw}</pose>
  <link name="l"><sensor name="cam" type="camera"><always_on>1</always_on><update_rate>2</update_rate>
    <camera><horizontal_fov>1.3</horizontal_fov><image><width>1600</width><height>900</height></image>
      <clip><near>0.01</near><far>30</far></clip><save enabled="true"><path>{img}</path></save></camera>
  </sensor></link></model>'''
w = open(world).read().replace('  </world>', model + '\n' + rays + '\n' + cam + '\n  </world>')
open(out, 'w').write(w)
EOF
export DISPLAY=${DISPLAY:-:0}
export LIBGL_ALWAYS_SOFTWARE=${SHOT_SOFTWARE:-1}   # WSL d3d12 surucusu ekransiz render'da gurultu uretiyor
timeout -k 3 60 gzserver $T/shot.world > $T/gz.log 2>&1 &
sleep 45
pkill -f '^gzserver /tmp/biobot_shot' 2>/dev/null
last=$(ls $T/img/*.png $T/img/*.jpg 2>/dev/null | tail -1)
if [ -n "$last" ]; then
  OUTF=${OUT:-lidar_bug.png}
  python3 -c "import sys; from PIL import Image; Image.open(sys.argv[1]).save(sys.argv[2])" "$last" "$WS/evidence/$OUTF" \
    && echo "kaydedildi: evidence/$OUTF"
else
  echo "GORUNTU YOK"; tail -5 $T/gz.log
fi
