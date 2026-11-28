#!/bin/bash
# Adim 4/6: N bocek otonom haritalama, T SIMULASYON saniyesi.
# Kullanim: tests/test_mapping.sh [sure_sn=600] [robot_sayisi=1] [cikti_adi=04_map]
T=${1:-600}; N=${2:-1}; NAME=${3:-04_map}
WS=${BIYOBOT_WS:-$HOME/biyobot_ws}; OUT=$WS/evidence/$NAME
rm -rf "$OUT"; mkdir -p "$OUT"
cd "$WS"
bash tools/mem_guard.sh "$OUT/memory.txt" 400 & GUARD=$!   # RAM bekcisi (WSL kilitlenmesin)
trap 'kill $GUARD 2>/dev/null' EXIT
export SLAM=${SLAM:-1}   # SLAM=0: sadece fizik + bocek davranisi (olcekleme siniri olcumu)
./start_sim.sh "$N" "${WORLD:-worlds/arena.world}" || exit 1   # WORLD=worlds/arena_low.world ARENA=arena_low ...
source ${BIYOBOT_WS:-$HOME/biyobot_ws}/env.sh
robots=$(seq -f "biyobot_%g" 1 "$N" | tr '\n' ' ')
setsid nohup python3 nodes/track_logger.py "$OUT/track.csv" $robots > logs/track.log 2>&1 < /dev/null &
if [ "${CENTRAL:-0}" = 1 ]; then   # Faz 2: UWB sensor simulasyonu + merkez haritaci (SLAM'siz konum + ortak harita)
    setsid nohup python3 nodes/uwb_sim_node.py "${UWB_LAYOUT:-ring8}" $robots > logs/uwb_sim.log 2>&1 < /dev/null &
    setsid nohup python3 nodes/central_mapper_node.py "$OUT" "${UWB_LAYOUT:-ring8}" $robots > logs/central.log 2>&1 < /dev/null &
    if [ "${MESH:-0}" = 1 ]; then   # mesh radyo agi simulasyonu (veri bocekten bocege gecide)
        setsid nohup python3 nodes/mesh_sim_node.py $robots > logs/mesh_sim.log 2>&1 < /dev/null &
    fi
fi
[ "$SLAM" = 1 ] && setsid nohup python3 nodes/map_recorder.py "$OUT/maps" $robots > logs/maprec.log 2>&1 < /dev/null &
if [ "$N" -le 1 ]; then   # ham veri yedegi (cok robotta bag /tf'i kaciriyor; hizalama track.csv'den)
    setsid nohup ros2 bag record -o "$OUT/bag" /biyobot_1/tf /biyobot_1/tf_static /clock /biyobot_1/ground_truth \
        /biyobot_1/scan /biyobot_1/odom /biyobot_1/map > logs/bag.log 2>&1 < /dev/null &
fi
echo "[test] $N bocek, $T sim-sn otonom haritalama..."
python3 tools/wait_sim_time.py $((T/2)) "$OUT/resources.txt"
{ echo "--- yarida: bellek (MB)"; free -m | head -2; echo "--- en cok bellek kullanan 8 surec (RSS MB)";
  ps -eo rss,comm --sort=-rss | head -9 | awk 'NR>1{printf "%6.0f %s\n", $1/1024, $2}';
  echo "--- toplam surec RSS (MB): $(ps -eo rss= | awk '{s+=$1} END{printf "%.0f", s/1024}')"; } >> "$OUT/resources.txt"
python3 tools/wait_sim_time.py $((T - T/2)) "$OUT/resources.txt"
if [ "$SLAM" = 1 ]; then
    timeout -k 3 20 ros2s topic echo --once /biyobot_1/map --field info > "$OUT/biyobot_1_map_info.txt" 2>&1
    timeout -k 3 30 ros2 run nav2_map_server map_saver_cli -f "$OUT/biyobot_1_map" -t /biyobot_1/map \
        --ros-args -p use_sim_time:=true > logs/mapsaver.log 2>&1
fi
grep -h -E "Traceback" logs/*.log | head -5
cp logs/spawn_*.log "$OUT/" 2>/dev/null
cp logs/central.log logs/uwb_sim.log "$OUT/" 2>/dev/null
./stop_sim.sh
if [ "$SLAM" = 1 ]; then
    python3 tools/align_from_track.py "$OUT" $robots
    python3 tools/render_map.py "$OUT" $robots
fi
