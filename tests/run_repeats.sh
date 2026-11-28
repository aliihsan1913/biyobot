#!/bin/bash
# Tekrar kosulari: buyuk magara, ideal haberlesme, A (yalniz giris capalari) ve B (kurbaga, B3 ayarlari = varsayilan).
# Rastgelelik: biyolojik kaos (her kosuda farkli) + UWB gurultu tohumu (UWB_SEED). Ilk kosular (A, B3) tohum 1.
# Kullanim: tests/run_repeats.sh ["2 3"] [T=600]
cd ${BIYOBOT_WS:-$HOME/biyobot_ws}
SEEDS=${1:-"2 3"}; T=${2:-600}
for s in $SEEDS; do
  export UWB_SEED=$s
  VARIANTS="A_s$s B_s$s" bash tests/run_bigcave.sh "$T" 20 > "evidence/10_uwb/repeat_s$s.out" 2>&1
  echo "tohum $s bitti $(date +%T)"
done
python3 tools/aggregate_depth.py "A:bigcave_A,bigcave_A_s2,bigcave_A_s3" "B:bigcave_B3,bigcave_B_s2,bigcave_B_s3" \
  | tee evidence/10_uwb/repeat_summary.md
