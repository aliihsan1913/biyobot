#!/bin/bash
# Adim 7: olcekleme siniri. Hafifletilmis ayarlarla N bocek, T sim-sn.
#   SLAM=0 (varsayilan): sadece fizik + bocek davranisi (simulator + bocek katmani kac bocege dayaniyor?)
#   SLAM=1             : bocek basina SLAM dahil
# Kullanim: tests/run_scale.sh [T=60] [sayilar="20 35 50"] [cikti=09_scale]
T=${1:-60}; COUNTS=${2:-"20 35 50"}; DIR=${3:-09_scale}
cd ${BIYOBOT_WS:-$HOME/biyobot_ws}
export BUGS_PER_PROC=10 LIDAR_HZ=5 ODOM_HZ=20 SLAM=${SLAM:-0}
mkdir -p "evidence/$DIR"
runs=""
for n in $COUNTS; do
    echo "=== $n bocek ($T sim-sn, SLAM=$SLAM) $(date +%T) ==="
    timeout -k 10 3600 bash tests/test_mapping.sh "$T" "$n" "$DIR/swarm_$n" > "evidence/$DIR/log_$n.out" 2>&1
    grep -E "HATA|RTF=|DURDU|RAM_SINIRI" "evidence/$DIR/log_$n.out" | tail -4 | cut -c1-200
    runs="$runs evidence/$DIR/swarm_$n"
done
python3 tools/scale_summary.py "evidence/$DIR" $runs
