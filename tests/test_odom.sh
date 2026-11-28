#!/bin/bash
# Odometri izolasyon testi: bos dunyada REMOTE modda duz git / yerinde don; enkoder odometrisi vs gercek.
# Kullanim: tests/test_odom.sh [cikti_adi=08_odom/base]
NAME=${1:-08_odom/base}
cd ${BIYOBOT_WS:-$HOME/biyobot_ws}
OUT=evidence/$NAME; rm -rf "$OUT"; mkdir -p "$OUT"
MODE=REMOTE ./start_sim.sh 1 /usr/share/gazebo-11/worlds/empty.world || exit 1
source ${BIYOBOT_WS:-$HOME/biyobot_ws}/env.sh
setsid nohup python3 nodes/track_logger.py "$OUT/track.csv" biyobot_1 > logs/track.log 2>&1 < /dev/null &
sleep 2
drive() { timeout -k 2 "$1" ros2 topic pub -r 10 /biyobot_1/remote_cmd geometry_msgs/msg/Twist "$2" >/dev/null 2>&1; }
drive 10 "{linear: {x: 0.15}}"
drive 10 "{angular: {z: 1.5}}"
drive 10 "{linear: {x: 0.15}}"
drive 10 "{angular: {z: -1.5}}"
drive 10 "{linear: {x: 0.12}, angular: {z: 0.6}}"
sleep 1
./stop_sim.sh >/dev/null
python3 - "$OUT/track.csv" <<'EOF'
import csv, math, sys
R = [r for r in csv.DictReader(open(sys.argv[1])) if r['ox']]
g0, o0 = R[0], R[0]
d = float(g0['yaw']) - float(o0['oyaw']); c, s = math.cos(d), math.sin(d)
def ow(r):
    x, y = float(r['ox']) - float(o0['ox']), float(r['oy']) - float(o0['oy'])
    return float(g0['x']) + c * x - s * y, float(g0['y']) + s * x + c * y
gp = sum(math.hypot(float(b['x']) - float(a['x']), float(b['y']) - float(a['y'])) for a, b in zip(R, R[1:]))
op = sum(math.hypot(float(b['ox']) - float(a['ox']), float(b['oy']) - float(a['oy'])) for a, b in zip(R, R[1:]))
gyaw = sum(abs((float(b['yaw']) - float(a['yaw']) + math.pi) % (2 * math.pi) - math.pi) for a, b in zip(R, R[1:]))
oyaw = sum(abs((float(b['oyaw']) - float(a['oyaw']) + math.pi) % (2 * math.pi) - math.pi) for a, b in zip(R, R[1:]))
x, y = ow(R[-1])
yawerr = ((float(R[-1]['oyaw']) + d - float(R[-1]['yaw']) + math.pi) % (2 * math.pi) - math.pi)
print(f'yol gercek {gp:.2f} m / odom {op:.2f} m | toplam donus gercek {math.degrees(gyaw):.0f} / odom {math.degrees(oyaw):.0f} deg')
print(f'son konum hatasi {math.hypot(x - float(R[-1]["x"]), y - float(R[-1]["y"])):.3f} m, son yon hatasi {math.degrees(yawerr):.1f} deg')
EOF
