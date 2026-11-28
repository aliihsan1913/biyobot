#!/bin/bash
# Faz 2: canli merkez haritaci testi (UWB + jiroskop + teker, SLAM'siz ortak harita).
# Kullanim: [SLAM=1 karsilastirma icin] [WORLD=worlds/arena_low.world ARENA=arena_low] tests/test_central.sh T N cikti
T=${1:-120}; N=${2:-2}; NAME=${3:-10_uwb/central_smoke}
cd ${BIYOBOT_WS:-$HOME/biyobot_ws}
export CENTRAL=1 SLAM=${SLAM:-0}
bash tests/test_mapping.sh "$T" "$N" "$NAME"
source ${BIYOBOT_WS:-$HOME/biyobot_ws}/env.sh
OUT=evidence/$NAME
echo "--- merkez log"; grep -v -E '^\s*$' "$OUT/central.log" | tail -3
python3 tools/eval_central.py "$OUT"
