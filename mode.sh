#!/bin/bash
# Bocegin modunu degistirir.   ./mode.sh biyobot_1 remote    |   ./mode.sh biyobot_1 auto
# Tum boceklere:               ./mode.sh all remote
source ${BIYOBOT_WS:-$HOME/biyobot_ws}/env.sh
ns=${1:?kullanim: ./mode.sh <biyobot_N|all> <remote|auto>}
case "${2:-}" in
    remote|REMOTE) m=REMOTE ;;
    auto|AUTO|autonomous|AUTONOMOUS) m=AUTONOMOUS ;;
    *) echo "mod 'remote' ya da 'auto' olmali"; exit 1 ;;
esac
if [ "$ns" = all ]; then
    list=$(ls /tmp/biyobot/ 2>/dev/null | grep -o '^biyobot_[0-9]*\.urdf' | sed 's/\.urdf//')
else
    list=$ns
fi
for r in $list; do
    ros2 topic pub --once -w 1 "/$r/mode" std_msgs/msg/String "{data: $m}" >/dev/null 2>&1 &
done
wait
for r in $list; do
    echo "$r: $(timeout -k 3 5 ros2s topic echo --once /$r/mode_state --field data 2>/dev/null | head -1)"
done
