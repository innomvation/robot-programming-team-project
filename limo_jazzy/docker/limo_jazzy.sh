#!/bin/bash
# LIMO 호스트에서 limo_jazzy 컨테이너(바퀴·센서, ROS 2 Jazzy)를 만들고 켜고 끈다. 호스트에는 아무것도 설치·수정하지 않는다.
#
#   bash limo_jazzy.sh host-status   # 호스트 Humble 쪽(wego teleop_launch 등) 이 장치를 잡고 있는지 (읽기만)
#   bash limo_jazzy.sh host-stop     # 호스트 teleop_launch 를 PID 로 Ctrl+C (SIGINT). 이름으로 죽이지 않는다
#   bash limo_jazzy.sh create        # 컨테이너 만들기 (장치 넘기기). 노드는 아직 안 켬
#   bash limo_jazzy.sh up [launch 인자...]   # 컨테이너 안에서 limo_jazzy_bringup 켜기 (백그라운드, PID 파일)
#   bash limo_jazzy.sh status | log [줄수] | check [초] [--arm]
#   bash limo_jazzy.sh down          # 컨테이너 안 bringup 끄기 (PID 로 SIGINT)
#   bash limo_jazzy.sh remove        # 컨테이너 지우기 (이미지는 남김) -> 호스트 Humble 로 되돌리기 전에
#
# 환경 변수 (기본값은 "확인 필요" — docs/setup/limo_jazzy_port.md 2단계에서 호스트 값을 읽고 정한다):
#   LIMO_BASE_DEV   호스트 바퀴 직렬 장치      (기본 /dev/ttyTHS1, wego launch 의 port_name)
#   LIMO_LIDAR_DEV  호스트 라이다 장치         (기본 /dev/ydlidar, 없으면 /dev/serial/by-id/... 를 준다)
#   DEV_MODE        devices(기본: 필요한 장치만) | privileged(모든 /dev, 카메라가 안 잡힐 때)
#   ROS_DOMAIN_ID   (기본 0 = 팔 드라이버와 같게)   RMW_IMPLEMENTATION (기본 rmw_fastrtps_cpp)
#   FASTDDS_BUILTIN_TRANSPORTS (기본 UDPv4: 다른 컨테이너·호스트와 공유 메모리로는 안 넘어가는 문제 피함)
#   IPC_HOST=1      --ipc host 로 만들기 (팔 컨테이너도 ipc host 이면 FASTDDS_BUILTIN_TRANSPORTS=DEFAULT 로 공유 메모리 사용 가능, 확인 필요)
#   IMAGE (기본 limo-jazzy:0.1)  NAME (기본 limo_jazzy)
set -u
IMAGE=${IMAGE:-limo-jazzy:0.1}
NAME=${NAME:-limo_jazzy}
LIMO_BASE_DEV=${LIMO_BASE_DEV:-/dev/ttyTHS1}
LIMO_LIDAR_DEV=${LIMO_LIDAR_DEV:-/dev/ydlidar}
DEV_MODE=${DEV_MODE:-devices}
DOMAIN=${ROS_DOMAIN_ID:-0}
RMW=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
FDDS=${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}
SRC='source /opt/ros/jazzy/setup.bash && source /root/limo_jazzy_ws/install/setup.bash'
say() { echo "$(date '+%T') $*"; }

# 호스트에서 도는(컨테이너가 아닌) ROS 센서 프로세스. 컨테이너 안 프로세스는 cgroup 에 docker 가 있어 뺀다.
host_pids() {
  for p in $(pgrep -f 'teleop_launch.py|limo_base|ydlidar_ros2_driver_node|component_container|ekf_node|rosbridge_websocket' 2>/dev/null); do
    grep -q -E 'docker|containerd' /proc/$p/cgroup 2>/dev/null && continue
    [ "$p" = "$$" ] && continue
    echo "$p"
  done
}

case "${1:-status}" in
  host-status)
    pids=$(host_pids)
    if [ -z "$pids" ]; then say "호스트 Humble 센서 프로세스 없음 (장치 비어 있음)"; exit 0; fi
    say "호스트에서 도는 것 (이게 있으면 컨테이너가 같은 장치를 못 연다):"
    for p in $pids; do echo "  $p $(tr '\0' ' ' < /proc/$p/cmdline | cut -c1-150)"; done
    for d in "$LIMO_BASE_DEV" "$LIMO_LIDAR_DEV"; do
      [ -e "$d" ] && echo "  $d -> $(readlink -f "$d") 연 프로세스: $(fuser "$(readlink -f "$d")" 2>/dev/null || echo '모름(권한)')"
    done
    exit 1 ;;
  host-stop)
    lp=$(for p in $(host_pids); do tr '\0' ' ' < /proc/$p/cmdline | grep -q 'teleop_launch.py' && echo $p; done | head -1)
    if [ -z "$lp" ]; then say "호스트 teleop_launch 없음"; else
      say "호스트 teleop_launch PID $lp 에 SIGINT"; kill -INT "$lp"
      for _ in $(seq 20); do [ -d /proc/$lp ] || break; sleep 1; done
      [ -d /proc/$lp ] && say "아직 살아 있음 -> 그 터미널에서 Ctrl+C 한 번 더, 또는 kill -INT $lp"
    fi
    left=$(host_pids); [ -n "$left" ] && { say "남은 호스트 프로세스: $left (따로 켠 rosbridge 9091 등. 확인 뒤 PID 로 끈다)"; exit 1; }
    say "호스트 센서 프로세스 모두 꺼짐"; exit 0 ;;
  create)
    docker inspect "$NAME" >/dev/null 2>&1 && { say "$NAME 이미 있음 (지우려면 remove)"; exit 0; }
    devs=()
    if [ "$DEV_MODE" = privileged ]; then
      devs=(--privileged -v /dev:/dev)
    else
      [ -e "$LIMO_BASE_DEV" ] || { say "바퀴 장치 $LIMO_BASE_DEV 없음 (LIMO_BASE_DEV 로 지정)"; exit 2; }
      [ -e "$LIMO_LIDAR_DEV" ] || { say "라이다 장치 $LIMO_LIDAR_DEV 없음 (LIMO_LIDAR_DEV 로 지정, ls -l /dev/serial/by-id)"; exit 2; }
      # 바퀴: 컨테이너 안에서도 같은 이름 (launch base_port 는 /dev 뒤 이름). 라이다: 컨테이너 안 /dev/ydlidar (config/ydlidar_limo.yaml)
      devs=(--device "$(readlink -f "$LIMO_BASE_DEV"):$LIMO_BASE_DEV"
            --device "$(readlink -f "$LIMO_LIDAR_DEV"):/dev/ydlidar"
            # 카메라(Orbbec, libusb): USB 버스 전체 + 문자 장치 189(usb) 접근 허용 + udev 정보(핫플러그·이름)는 읽기만
            -v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule 'c 189:* rmw' -v /run/udev:/run/udev:ro)
    fi
    [ "${IPC_HOST:-0}" = 1 ] && devs+=(--ipc host)
    docker run -d --name "$NAME" --restart no --network host \
      -e ROS_DOMAIN_ID="$DOMAIN" -e RMW_IMPLEMENTATION="$RMW" -e FASTDDS_BUILTIN_TRANSPORTS="$FDDS" \
      -e LIMO_BASE_PORT="${LIMO_BASE_DEV#/dev/}" \
      "${devs[@]}" "$IMAGE" sleep infinity && say "$NAME 만듦 ($DEV_MODE, domain $DOMAIN, $RMW, $FDDS)" ;;
  up)
    shift
    docker start "$NAME" >/dev/null || exit 2
    pids=$(host_pids); [ -n "$pids" ] && { say "호스트 센서 프로세스가 아직 있음: $pids -> host-stop 먼저"; exit 3; }
    if docker exec "$NAME" bash -c '[ -s /tmp/bringup.pid ] && kill -0 $(cat /tmp/bringup.pid) 2>/dev/null'; then say "이미 켜져 있음"; exit 0; fi
    docker exec "$NAME" bash -c "$SRC && setsid nohup ros2 launch limo_jazzy_bringup limo_jazzy_bringup.launch.py base_port:=\$LIMO_BASE_PORT $* > /tmp/bringup.log 2>&1 < /dev/null & echo \$! > /tmp/bringup.pid"
    sleep 8; "$0" status ;;
  down)
    docker exec "$NAME" bash -c 'p=$(cat /tmp/bringup.pid 2>/dev/null); [ -n "$p" ] && kill -INT $p 2>/dev/null; for i in $(seq 15); do kill -0 $p 2>/dev/null || exit 0; sleep 1; done; kill -TERM $p; exit 1' \
      && say "꺼짐" || say "15 s 안에 안 꺼져 SIGTERM 보냄" ;;
  status)
    docker ps -a --filter "name=^${NAME}$" --format '{{.Names}} {{.Status}}'
    docker exec "$NAME" bash -c "$SRC && p=\$(cat /tmp/bringup.pid 2>/dev/null); kill -0 \$p 2>/dev/null && echo \"bringup PID \$p 살아 있음\" || echo 'bringup 꺼짐'; ros2 node list 2>/dev/null" ;;
  log)
    docker exec "$NAME" tail -n "${2:-60}" /tmp/bringup.log ;;
  check)
    shift; docker exec "$NAME" bash -c "$SRC && python3 /root/limo_jazzy_tools/check_limo_topics.py $*" ;;
  remove)
    "$0" down >/dev/null 2>&1; docker rm -f "$NAME" && say "$NAME 지움 (이미지 $IMAGE 는 남김)" ;;
  *) sed -n 2,20p "$0"; exit 1 ;;
esac
