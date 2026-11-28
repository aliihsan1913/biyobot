#!/bin/bash
# Bocegi klavyeyle sur (once REMOTE moduna alir). Cikis: Ctrl+C, sonra istersen ./mode.sh biyobot_1 auto
#   ./drive.sh biyobot_1
source ${BIYOBOT_WS:-$HOME/biyobot_ws}/env.sh
ns=${1:-biyobot_1}
"$(dirname "$0")/mode.sh" "$ns" remote
echo "Tuslar: i=ileri  ,=geri  j/l=don  k=dur   (hiz: q/z)   -- bocegin titremesi devam eder"
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
    -r cmd_vel:=/$ns/remote_cmd -p speed:=0.15 -p turn:=1.2
