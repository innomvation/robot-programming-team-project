#!/usr/bin/env bash
# 배치가 바뀌면 시연장 지도·가구 지도를 다시 만든다 (LIMO 호스트에서 실행). 12/14 손으로 한 순서를 그대로 묶음.
#   bash remap.sh start [이름]   BT·Nav2·위치 추정 끔 → 스캔 중계 + slam_toolbox 켬. 그 다음 리모컨으로 천천히 몰기
#                                (식기함·식탁 둘레 한 바퀴, 붙을 면은 가까이). 끝에 LIMO 를 출발 자리·출발 방향에 세운다
#   bash remap.sh save           지도 저장 (~/maps/room_<이름>.*) + 지금 LIMO 자세 (= 출발 자리) 기록. 가구는 노트북에서
#                                python3 tools/limo_boot/remap_furniture.py <이름> 으로 뽑아 그림으로 확인
#   bash remap.sh apply <파일>   확인한 가구 지도를 ~/.config/ts_demo/map.yaml 로 (백업 후) → 위치 추정·Nav2·BT 다시 켬
#   bash remap.sh cancel         지도 만들기 끄고 원래대로 다시 켬 (map.yaml 안 바꿈)
# 주의: 라이다 빔 수가 하나 모자라 slam_toolbox 가 "248 readings, expected 249" 로 스캔을 버린다 → angle_max 를 맞춘
#       중계 (/scan → /scan_slam) 를 같이 켠다. 프로세스는 pid 파일로만 끈다 (bash -c 안 pkill -f 는 자기 자신을 끔).
set -u
J=$HOME/limo_jazzy/docker/limo_jazzy.sh
A=ts_apps
STATE=$HOME/maps/.remap_name
mkdir -p "$HOME/maps"
say() { echo "$(date +%H:%M:%S) $*"; }
in_apps() { docker exec -i "$A" bash -lc "source /opt/ros/jazzy/setup.bash; $1"; }

stop_slam() {
  for f in /tmp/slam_remap.pid /tmp/scan_fix_remap.pid; do
    docker exec "$A" bash -c "p=\$(cat $f 2>/dev/null); [ -n \"\$p\" ] && kill \$p 2>/dev/null; rm -f $f" || true
  done
  for p in $(docker exec "$A" pgrep -f async_slam_toolbox_node 2>/dev/null) $(docker exec "$A" pgrep -f scan_fix_remap.py 2>/dev/null); do
    docker exec "$A" kill "$p" 2>/dev/null || true
  done
  sleep 2
}

stack_up() { bash "$J" loc-up 2>&1 | tail -1; bash "$J" nav2-up 2>&1 | tail -1; bash "$J" bt-up 2>&1 | tail -1; }

case "${1:-}" in
  start)
    NAME=${2:-$(date +%m%d_%H%M)}
    echo "$NAME" > "$STATE"
    say "지도 만들기 시작: room_$NAME"
    bash "$J" bt-down 2>&1 | tail -1; bash "$J" nav2-down 2>&1 | tail -1; bash "$J" loc-down 2>&1 | tail -1
    stop_slam
    docker exec -i "$A" bash -c 'cat > /tmp/scan_fix_remap.py' <<'PY'
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node('scan_fix_remap')
pub = n.create_publisher(LaserScan, '/scan_slam', qos_profile_sensor_data)
def cb(m):
    m.angle_max = m.angle_min + (len(m.ranges) - 1) * m.angle_increment
    pub.publish(m)
n.create_subscription(LaserScan, '/scan', cb, qos_profile_sensor_data)
rclpy.spin(n)
PY
    docker exec "$A" bash -c 'sed -E -e "s#^(\s+)base_frame: .*#\1base_frame: base_link#" -e "s#^(\s+)scan_topic: .*#\1scan_topic: /scan_slam#" \
        -e "s#^(\s+)mode: .*#\1mode: mapping#" -e "s#^(\s+)resolution: .*#\1resolution: 0.03#" \
        /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml > /tmp/slam_remap.yaml'
    in_apps "setsid nohup python3 -u /tmp/scan_fix_remap.py > /tmp/scan_fix_remap.log 2>&1 < /dev/null & echo \$! > /tmp/scan_fix_remap.pid
      setsid nohup ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file /tmp/slam_remap.yaml > /tmp/slam_remap.log 2>&1 < /dev/null & echo \$! > /tmp/slam_remap.pid"
    for i in $(seq 20); do in_apps "ros2 lifecycle get /slam_toolbox 2>/dev/null" | grep -q unconfigured && break; sleep 1; done
    in_apps "ros2 lifecycle set /slam_toolbox configure" | tail -1
    for i in $(seq 20); do in_apps "ros2 lifecycle get /slam_toolbox 2>/dev/null" | grep -q inactive && break; sleep 1; done
    in_apps "ros2 lifecycle set /slam_toolbox activate" | tail -1
    sleep 4
    st=$(in_apps "ros2 lifecycle get /slam_toolbox 2>/dev/null")
    echo "$st" | grep -q active || { say "slam_toolbox 가 active 가 아님: $st (로그 ts_apps:/tmp/slam_remap.log)"; exit 2; }
    in_apps "timeout 10 ros2 topic echo --once /map --field info.width" >/dev/null 2>&1 && say "지도 나옴. 이제 천천히 몰고, 끝에 출발 자리·방향에 세운 뒤 'bash remap.sh save'" \
      || say "경고: /map 이 아직 안 나옴 (조금 움직이면 나옴)"
    ;;
  save)
    NAME=$(cat "$STATE" 2>/dev/null) || { say "start 를 먼저"; exit 1; }
    in_apps "cd /tmp && ros2 run nav2_map_server map_saver_cli -f /tmp/room_$NAME --ros-args -p map_subscribe_transient_local:=true 2>&1 | grep -E 'saved|Fail' | tail -1
      ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \"{filename: /tmp/room_$NAME}\" >/dev/null 2>&1
      timeout 8 ros2 run tf2_ros tf2_echo map base_link 2>&1 | grep -m1 -A3 Translation > /tmp/room_${NAME}_pose.txt; cat /tmp/room_${NAME}_pose.txt"
    for f in room_$NAME.pgm room_$NAME.yaml room_$NAME.posegraph room_$NAME.data room_${NAME}_pose.txt; do docker cp "$A:/tmp/$f" "$HOME/maps/$f" 2>/dev/null; done
    ls -la "$HOME/maps/room_$NAME"* | awk '{print $5, $9}'
    say "저장함. 노트북에서: python3 tools/limo_boot/remap_furniture.py $NAME  (그림 확인 → 'bash remap.sh apply ~/maps/furniture_map_$NAME.yaml')"
    say "지도 만들기는 아직 켜져 있음 (더 몰고 다시 save 가능). 끝내려면 apply 또는 cancel"
    ;;
  apply)
    F=${2:-}; [ -f "$F" ] || { say "가구 지도 파일이 없음: $F"; exit 1; }
    C=$HOME/.config/ts_demo; mkdir -p "$HOME/ts_backup"
    B=$HOME/ts_backup/map_before_remap_$(date +%m%d_%H%M).yaml
    cp -p "$C/map.yaml" "$B" && say "백업: $B"
    docker cp "$F" "$A:/tmp/furniture_new.yaml"
    docker exec "$A" bash -c "cp /tmp/furniture_new.yaml /home/wego/.config/ts_demo/map.yaml" && say "map.yaml 바꿈"
    stop_slam
    stack_up
    sleep 3
    in_apps "timeout 6 ros2 topic echo --once --full-length /ts/localizer/furniture_list 2>/dev/null | head -1" | cut -c1-300
    ;;
  cancel)
    stop_slam
    stack_up
    ;;
  *) sed -n 2,10p "$0"; exit 1 ;;
esac
