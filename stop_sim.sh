#!/bin/bash
# Biyobot simulasyonundaki tum surecleri durdurur (once nazikce, 5 sn sonra zorla).
# Desenler komut satirinin BASINA sabitlenir (^): icinde bu adlar gecen baska komutlari (orn. bir
# sarmalayici 'bash -c ...') yanlislikla oldurmesin.
PATS=(
  '^python3 (nodes/)?(bug_process|bio_chaos_node|combiner_node|control_patrol|mode_mux_node|explorer_node|traversability_node|track_logger|map_recorder|uwb_sim_node|central_mapper_node|mesh_sim_node)\.py'
  '^/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher'
  '^/opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node'
  '^/usr/bin/python3 /opt/ros/humble/bin/ros2 (bag record|run robot_state_publisher|run slam_toolbox)'
  '^ros2 bag record'
  '^gzserver'
  '^(/usr/bin/python3 )?/opt/ros/humble/bin/fastdds discovery'
  'bin/fast-discovery-server'
  '^gzclient'
)
any_alive() { for p in "${PATS[@]}"; do pgrep -f "$p" >/dev/null && return 0; done; return 1; }
echo "Durduruluyor..."
for p in "${PATS[@]}"; do pkill -INT -f "$p"; done
for i in $(seq 1 10); do any_alive || break; sleep 0.5; done
for p in "${PATS[@]}"; do pkill -9 -f "$p"; done
for i in $(seq 1 10); do any_alive || break; sleep 0.5; done
if any_alive; then echo "UYARI: hala calisan surec var:"; for p in "${PATS[@]}"; do pgrep -af "$p"; done; exit 1; fi
# kill -9 ile olen ROS surecleri FastDDS paylasimli bellek dosyalarini birakir; birikince yeni
# surecler haberlesemiyor (topic gelmiyor/askida kaliyor). Hicbir ROS sureci yokken temizle.
(source /opt/ros/humble/setup.bash >/dev/null 2>&1; timeout -k 3 15 ros2 daemon stop >/dev/null 2>&1)
if ! pgrep -f "^(/usr/bin/)?python3 .*(/opt/ros/humble|\.py)|^/opt/ros/humble/lib" >/dev/null; then
    rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
fi
echo "Hepsi durduruldu."
