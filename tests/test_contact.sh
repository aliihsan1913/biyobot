#!/bin/bash
# Temas katmani testi: alcak molozlu arenada N bocek, T sim-sn haritalama + gecilebilirlik + temas degerlendirmesi.
# Kullanim: tests/test_contact.sh [T=600] [N=5] [cikti=07_contact/run_N]
T=${1:-600}; N=${2:-5}
cd ${BIYOBOT_WS:-$HOME/biyobot_ws}
export WORLD=worlds/arena_low.world ARENA=arena_low
RUN=${3:-07_contact/run_$N}
bash tests/test_mapping.sh "$T" "$N" "$RUN"
robots=$(seq -f "biyobot_%g" 1 "$N" | tr '\n' ' ')
echo "temas olayi: $(($(wc -l < evidence/$RUN/bumps.csv) - 1))"
python3 tools/traversability.py "evidence/$RUN" $robots > /dev/null
python3 tools/contact_layer.py "evidence/$RUN" $robots
