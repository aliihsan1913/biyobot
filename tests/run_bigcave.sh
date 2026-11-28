#!/bin/bash
# Faz 2: BUYUK magara (11.7 x 11.7 m labirent, 75 m tunel). Sabit UWB capasi yalniz girista (cave3); bocekler girista.
#   A = yalniz giris capalari,  B = + bocek-bocek UWB + kurbaga sicramasi (butunluk + kayip tespiti dahil)
# Kullanim: [VARIANTS="A B"] tests/run_bigcave.sh [T=600] [N=20]
T=${1:-600}; N=${2:-20}
cd ${BIYOBOT_WS:-$HOME/biyobot_ws}
python3 tools/make_bigcave.py "$N" || exit 1
export WORLD=worlds/bigcave.world ARENA=bigcave UWB_WORLD=bigcave UWB_LAYOUT=cave3 CENTRAL_N=238
export BUGS_PER_PROC=10 LIDAR_HZ=5 ODOM_HZ=20 IMU_HZ=20
source ${BIYOBOT_WS:-$HOME/biyobot_ws}/env.sh
for v in ${VARIANTS:-A B}; do
  if [ "${v:0:1}" = A ]; then export LEAPFROG=0 UWB_PEER=0; else export LEAPFROG=1 UWB_PEER=1; fi
  case "$v" in *M*) export MESH=1 ;; *) export MESH=0 ;; esac    # adinda M olan varyant: mesh haberlesme
  echo "=== $v (LEAPFROG=$LEAPFROG) $(date +%T)"
  timeout -k 10 5400 bash tests/test_central.sh "$T" "$N" "10_uwb/bigcave_$v" > "evidence/10_uwb/bigcave_$v.log" 2>&1
  python3 tools/diag_leapfrog.py "evidence/10_uwb/bigcave_$v" > "evidence/10_uwb/bigcave_$v/leapfrog_diag.txt" 2>&1
  python3 - "evidence/10_uwb/bigcave_$v/central_metrics.json" <<'EOF'
import json, sys
d = json.load(open(sys.argv[1]))
h = d['harita']['LiDAR+gecilebilirlik+temas']
print(f"  konum bulunan zaman %{d.get('konum_bulunan_zaman_yuzde')} | konum ortanca {d['konum']['ortanca_m']} m, %95 {d['konum']['p95_m']} m, yon {d['konum']['yon_ortanca_deg']} deg")
print(f"  kapsama %{h['kapsama_serbest_alan_yuzde']} | IoU {h['IoU_serbest']} | duvar IoU {h['IoU_dolu_bilinen_bolge_1hucre_tolerans']} | yanlis bos %{h['yanlis_bos_yuzde']} (tol %{h['yanlis_bos_1hucre_tolerans_yuzde']})")
print(f"  kurbaga: {d.get('kurbaga')}")
import os
m = sys.argv[1].replace('central_metrics.json', 'central_mesh.json')
if os.path.exists(m):
    print(f"  mesh: {json.load(open(m))['_toplam']}")
EOF
done
