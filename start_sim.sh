#!/bin/bash
# Biyobot simulasyonunu TEK KOMUTLA baslatir (headless gzserver).
# Kullanim:  ./start_sim.sh [robot_sayisi] [dunya_dosyasi]
#   ornek:   ./start_sim.sh 1
#            ./start_sim.sh 5 worlds/arena.world
# Spawn noktalari: SPAWN ortam degiskeni ya da <dunya>.spawn (satir: x y yaw); arena_* icin arena.spawn; yoksa izgara.
# Olcekleme ayarlari (ortam degiskeni):
#   BUGS_PER_PROC=10  bir Python surecinde kac bocek (varsayilan 1)
#   LIDAR_HZ=5        LiDAR yayin hizi (varsayilan 10). Isin sayisi/menzil DEGISMEZ.
#   ODOM_HZ=20        diff_drive odometri/TF hizi (varsayilan 50)
set -u
WS=${BIYOBOT_WS:-$HOME/biyobot_ws}
N=${1:-1}
WORLD=${2:-$WS/worlds/arena.world}
[ -f "$WORLD" ] || WORLD="$WS/$WORLD"
GEN=/tmp/biyobot
LOG=$WS/logs

fail() { echo "HATA: $*" >&2; echo "Ayrinti: $LOG/" >&2; exit 1; }
ok()   { echo "  [OK] $*"; }
alive() { pgrep -f -- "$1( |\$)" >/dev/null; }

[ -f "$WORLD" ] || fail "dunya dosyasi yok: $WORLD"
[[ "$N" =~ ^[0-9]+$ ]] && [ "$N" -ge 1 ] || fail "robot sayisi pozitif tam sayi olmali: $N"

echo "=== Biyobot: $N bocek, dunya: $(basename "$WORLD") ==="

echo "[1/6] Eski surecler temizleniyor"
"$WS/stop_sim.sh" >/dev/null 2>&1
unset GAZEBO_RESOURCE_PATH
source "$WS/env.sh"   # ROS + keşif sunucusu ortami (ROS_DISCOVERY_SERVER)
set -u
timeout -k 3 15 ros2 daemon stop >/dev/null 2>&1
rm -rf "$GEN"; mkdir -p "$GEN" "$LOG"
rm -f "$LOG"/*.log
ok "temiz"

echo "[2/6] keşif sunucusu + gzserver baslatiliyor"
setsid nohup fastdds discovery -i 0 -l 127.0.0.1 -p 11811 > "$LOG/discovery.log" 2>&1 < /dev/null &
sleep 2
pgrep -f "fast-discovery-server|fastdds discovery" >/dev/null || fail "keşif sunucusu baslamadi: $(tail -3 "$LOG/discovery.log")"
# -u: fizik DURAKLATILMIS baslar; bocekler yerlestirilince acilir (cok bocekte spawn hizli ve takilmasiz)
setsid nohup gzserver -u "$WORLD" -s libgazebo_ros_init.so -s libgazebo_ros_factory.so --verbose \
    > "$LOG/gzserver.log" 2>&1 < /dev/null &
echo $! > "$LOG/gzserver.pid"
sleep 2
pgrep -x gzserver >/dev/null || fail "gzserver coktu: $(tail -5 "$LOG/gzserver.log")"
ok "gzserver canli"

echo "[3/6] Spawn noktalari"
SPAWNFILE="${SPAWN:-${WORLD%.*}.spawn}"     # SPAWN=...: ayni dunyada farkli baslangic (or. worlds/arena_cave.spawn)
# arena varyantlari (arena_low ...) arena.spawn'i kullanir: ayri bir kopya tutulmaz
if [ ! -f "$SPAWNFILE" ] && [[ "$(basename "$WORLD")" == arena_* ]]; then SPAWNFILE="$(dirname "$WORLD")/arena.spawn"; fi
SX=(); SY=(); SYAW=()
if [ -f "$SPAWNFILE" ]; then
    while read -r x y yaw; do
        [[ -z "$x" || "$x" == \#* ]] && continue
        SX+=("$x"); SY+=("$y"); SYAW+=("${yaw:-0}")
    done < "$SPAWNFILE"
    ok "${#SX[@]} nokta $(basename "$SPAWNFILE") dosyasindan"
fi
for i in $(seq ${#SX[@]} $((N-1))); do   # eksik kalanlar icin izgara
    SX+=("$(python3 -c "print(round(0.4*($i%5),2))")")
    SY+=("$(python3 -c "print(round(0.4*($i//5),2))")")
    SYAW+=(0)
done

echo "[4/6] $N bocek spawn ediliyor (tek surecten, zaman asimi + yeniden deneme)"
: > "$GEN/spawn_list.txt"
for i in $(seq 1 "$N"); do
    ns="biyobot_$i"; k=$((i-1))
    python3 "$WS/tools/make_urdf.py" "$ns" "$GEN" >/dev/null || fail "$ns URDF uretilemedi"
    echo "$ns $GEN/$ns.urdf ${SX[$k]} ${SY[$k]} ${SYAW[$k]}" >> "$GEN/spawn_list.txt"
done
timeout -k 5 $(( 60 + N * 200 )) python3 "$WS/tools/spawn_many.py" "$GEN/spawn_list.txt" | tee "$LOG/spawn.log"
[ "${PIPESTATUS[0]}" = 0 ] || fail "spawn basarisiz: $(grep HATA "$LOG/spawn.log" | tail -1)"

start_slam() {   # $1 = biyobot_N
    setsid nohup /opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node --ros-args -r __ns:=/$1 \
        -r /map:=/$1/map -r /map_metadata:=/$1/map_metadata -r /tf:=/$1/tf -r /tf_static:=/$1/tf_static \
        --params-file "$GEN/${1}_slam.yaml" >> "$LOG/slam_$1.log" 2>&1 < /dev/null &
}
start_rsp() {    # ikili dosya dogrudan (ros2 run sarmalayicisi robot basina ~70 MB bosa harciyor)
    setsid nohup /opt/ros/humble/lib/robot_state_publisher/robot_state_publisher \
        --ros-args -r __ns:=/$1 -r /tf:=/$1/tf -r /tf_static:=/$1/tf_static \
        --params-file "$GEN/${1}_rsp.yaml" >> "$LOG/rsp_$1.log" 2>&1 < /dev/null &
}
kill_node() {    # $1 = ikili adi, $2 = ns  (biyobot_1 biyobot_10'u yakalamasin)
    pkill -f "$1 --ros-args -r __ns:=/$2( |\$)"; sleep 1
}

timeout -k 3 30 ros2 service call /unpause_physics std_srvs/srv/Empty > "$LOG/unpause.log" 2>&1 \
    && ok "fizik baslatildi" || fail "fizik baslatilamadi (/unpause_physics): $(tail -2 "$LOG/unpause.log")"

echo "[5/6] Robot basina robot_state_publisher + kontrol katmanlari"
cd "$WS"
for i in $(seq 1 "$N"); do start_rsp "biyobot_$i"; done
# bocegin 3 katmani (bio_chaos + mode_mux + combiner) ayni surecte; BUGS_PER_PROC bocek bir surece
BPP=${BUGS_PER_PROC:-1}
for s in $(seq 1 "$BPP" "$N"); do
    e=$(( s + BPP - 1 )); [ "$e" -gt "$N" ] && e=$N
    grp=$(seq -f "biyobot_%g" "$s" "$e" | tr '\n' ' ')
    setsid nohup python3 nodes/bug_process.py $grp "${MODE:-AUTONOMOUS}" > "$LOG/bug_${s}-${e}.log" 2>&1 < /dev/null &
done
sleep 3

echo "[6/6] Dogrulama"
bad=0
for i in $(seq 1 "$N"); do
    ns="biyobot_$i"
    alive "bug_process.py.* $ns" || { echo "  [X] $ns: bocek sureci calismiyor"; bad=1; }
    alive "__ns:=/$ns" || { echo "  [X] $ns: robot_state_publisher calismiyor"; bad=1; }
done
LIM=$(( N * 2 > 40 ? N * 2 : 40 ))   # cok bocekte acilis yavas
timeout -k 3 $((LIM + 20)) python3 "$WS/tools/check_topics.py" "$N" "$LIM" || bad=1
[ $bad -eq 0 ] || fail "bazi parcalar ayaga kalkmadi"
if [ "${SLAM:-0}" = 1 ]; then   # SLAM=1 ./start_sim.sh ...  -> robot basina slam_toolbox, /$ns/map
    # Once TF zinciri: SLAM, {ns}/odom->lidar_link olmadan tarama isleyemez ve sonsuza kadar
    # 'queue is full' der. Eksik statik TF -> o robotun robot_state_publisher'ini yeniden baslat.
    for attempt in 1 2 3; do
        res=$(timeout -k 3 60 python3 "$WS/tools/check_tf.py" "$N" 40)
        miss_rsp=$(echo "$res" | grep '^TF_EKSIK_RSP:' | cut -d: -f2)
        miss_odom=$(echo "$res" | grep '^TF_EKSIK_ODOM:' | cut -d: -f2)
        [ -z "$miss_rsp$miss_odom" ] && { ok "$N bocegin TF zinciri tam"; break; }
        [ "$attempt" = 3 ] && fail "TF zinciri eksik. rsp:$miss_rsp  odom(diff_drive):$miss_odom"
        for ns in $miss_rsp; do
            echo "  [!] $ns statik TF yok, robot_state_publisher yeniden baslatiliyor"
            kill_node robot_state_publisher "$ns"; start_rsp "$ns"
        done
        sleep 3
    done
    for i in $(seq 1 "$N"); do
        python3 "$WS/tools/make_slam_params.py" "biyobot_$i" "$GEN" >/dev/null
        start_slam "biyobot_$i"
    done
    # merkez: gecilebilirlik + temas katmani (/biyobot_N/traversed, /contacts, /map_fused)
    setsid nohup python3 nodes/traversability_node.py $(seq -f "biyobot_%g" 1 "$N") \
        > "$LOG/traversability.log" 2>&1 < /dev/null &
    # yine de ilk harita gelmeyen olursa: rsp + SLAM'i bir kez yeniden baslat
    for attempt in 1 2; do
        res=$(timeout -k 3 120 python3 "$WS/tools/check_topics.py" "$N" 90 map)   # 10 bocekte RTF~0.5: ilk harita gec gelir
        miss=$(echo "$res" | grep '^MAP_EKSIK:' | cut -d: -f2)
        [ -z "$miss" ] && { ok "$N bocegin SLAM haritasi geliyor"; break; }
        [ "$attempt" = 2 ] && fail "SLAM haritasi gelmeyen bocek:$miss"
        for ns in $miss; do
            echo "  [!] $ns SLAM haritasi yok, rsp + SLAM yeniden baslatiliyor"
            kill_node async_slam_toolbox_node "$ns"; kill_node robot_state_publisher "$ns"
            start_rsp "$ns"; sleep 2; start_slam "$ns"
        done
        sleep 5
    done
fi
echo "=== HAZIR. Durum: ./status_sim.sh   Durdur: ./stop_sim.sh ==="
