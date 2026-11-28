# Biyobot ortak ROS ortami. Tum script'ler bunu source eder:  source <depo>/env.sh
# BIYOBOT_WS: depo kok klasoru (bu dosyanin bulundugu yer). Script'ler bunu kullanir; varsayilan ~/biyobot_ws.
# FastDDS kesif sunucusu: cok bocekte (20+) varsayilan her-surec-herkesi-kesfeder modu tikaniyor;
# merkezi kesif sunucusu (start_sim.sh baslatir, 127.0.0.1:11811) bunu cozer.
set +u
export BIYOBOT_WS="${BIYOBOT_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}"
source /opt/ros/humble/setup.bash >/dev/null 2>&1
[ -f "$BIYOBOT_WS/install/setup.bash" ] && source "$BIYOBOT_WS/install/setup.bash" >/dev/null 2>&1
export ROS_DISCOVERY_SERVER=127.0.0.1:11811
# Inceleme komutlari (ros2 topic echo/list ...) icin: tum grafigi goren super istemci -> 'ros2s ...'
case ":$PATH:" in *":$BIYOBOT_WS/tools:"*) ;; *) export PATH="$BIYOBOT_WS/tools:$PATH" ;; esac
