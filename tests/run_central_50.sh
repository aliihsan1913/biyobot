#!/bin/bash
# Faz 2: merkez haritaci ile 50 bocek (SLAM yok). Adim 7'deki olcekleme ayarlari + IMU 20 Hz.
# Kullanim: tests/run_central_50.sh [T=120] [N=50] [cikti=10_uwb/central_50]
T=${1:-120}; N=${2:-50}; NAME=${3:-10_uwb/central_$N}
cd ${BIYOBOT_WS:-$HOME/biyobot_ws}
export BUGS_PER_PROC=10 LIDAR_HZ=5 ODOM_HZ=20 IMU_HZ=20
OUT=evidence/$NAME
mkdir -p evidence/10_uwb
# islemci izleyici: merkez, gzserver, toplam yuk (10 sn'de bir)
( while true; do
    c=$(ps -eo pcpu,args | awk '/^ *[0-9.]+ python3 central_mapper_node/{print $1}' | head -1)
    g=$(ps -eo pcpu,args | awk '/^ *[0-9.]+ gzserver/{print $1}' | head -1)
    echo "$(date +%T) merkez_cpu=${c:-yok} gzserver_cpu=${g:-yok} yuk=$(cut -d' ' -f1 /proc/loadavg) bos_MB=$(free -m | awk '/Mem/{print $7}')"
    sleep 10
  done ) > evidence/10_uwb/central_${N}_cpu.txt 2>&1 &
MON=$!
timeout -k 10 3600 bash tests/test_central.sh "$T" "$N" "$NAME"
kill $MON 2>/dev/null
echo "--- islemci ornekleri (son 6)"; tail -6 evidence/10_uwb/central_${N}_cpu.txt
cp evidence/10_uwb/central_${N}_cpu.txt "$OUT/" 2>/dev/null
grep -E 'RTF|zirve' "$OUT/resources.txt" "$OUT/memory.txt" 2>/dev/null | tail -4
