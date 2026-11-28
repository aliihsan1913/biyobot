#!/bin/bash
# Faz 2: magara senaryosu. Sabit UWB capasi YALNIZ giriste (cave3), 20 bocek giristen baslar.
#   A) yalniz giris capalari     B) giris capalari + bocek-bocek UWB + kurbaga sicramasi
# Kullanim: tests/run_leapfrog.sh [T=300] [N=20]
T=${1:-300}; N=${2:-20}
cd ${BIYOBOT_WS:-$HOME/biyobot_ws}
python3 tools/make_arena_cave.py "$N" 2.0
export WORLD=worlds/arena.world SPAWN=worlds/arena_cave.spawn ARENA=arena UWB_LAYOUT=cave3
export BUGS_PER_PROC=10 LIDAR_HZ=5 ODOM_HZ=20 IMU_HZ=20
source ${BIYOBOT_WS:-$HOME/biyobot_ws}/env.sh
for v in ${VARIANTS:-A B}; do      # A = yalniz giris capalari; B* = + kurbaga sicramasi (or. VARIANTS="B2")
  if [ "${v:0:1}" = A ]; then export LEAPFROG=0 UWB_PEER=0; else export LEAPFROG=1 UWB_PEER=1; fi
  echo "=== $v (LEAPFROG=$LEAPFROG) $(date +%T)"
  timeout -k 10 3600 bash tests/test_central.sh "$T" "$N" "10_uwb/cave_$v" > "evidence/10_uwb/cave_$v.log" 2>&1
  python3 tools/diag_leapfrog.py "evidence/10_uwb/cave_$v" > "evidence/10_uwb/cave_$v/leapfrog_diag.txt" 2>&1
  python3 - "evidence/10_uwb/cave_$v/central_metrics.json" <<'EOF'
import json, sys
d = json.load(open(sys.argv[1]))
h = d['harita']['LiDAR+gecilebilirlik+temas']
print(f"  konum bulunan zaman %{d.get('konum_bulunan_zaman_yuzde')} | konum ortanca {d['konum']['ortanca_m']} m, %95 {d['konum']['p95_m']} m, yon {d['konum']['yon_ortanca_deg']} deg")
print(f"  kapsama %{h['kapsama_serbest_alan_yuzde']} | IoU {h['IoU_serbest']} | duvar IoU {h['IoU_dolu_bilinen_bolge_1hucre_tolerans']} | yanlis bos %{h['yanlis_bos_yuzde']} (tol %{h['yanlis_bos_1hucre_tolerans_yuzde']})")
print(f"  kurbaga: {d.get('kurbaga')}")
EOF
done
