#!/bin/bash
# Buyuk magara + mesh haberlesme. Kullanim: tests/run_bigcave_mesh.sh [T=600] [N=20] [varyantlar="AM2 BM2"]
#   AM/BM  : ilk mesh hali (MESH_BUG_GYRO=0 MESH_SCAN_HZ=0 ile tekrar uretilebilir)
#   AM2/BM2: jiroskop bocekte integre + tarama 2.5 Hz (varsayilan)
cd ${BIYOBOT_WS:-$HOME/biyobot_ws}
V=${3:-"AM2 BM2"}
VARIANTS="$V" bash tests/run_bigcave.sh "${1:-600}" "${2:-20}" > "evidence/10_uwb/bigcave_mesh_${V// /_}.out" 2>&1
cat "evidence/10_uwb/bigcave_mesh_${V// /_}.out"
runs="evidence/10_uwb/bigcave_A evidence/10_uwb/bigcave_B3"
for v in $V; do runs="$runs evidence/10_uwb/bigcave_$v"; done
python3 tools/diag_depth.py $runs
