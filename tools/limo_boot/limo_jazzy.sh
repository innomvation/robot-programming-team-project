#!/bin/bash
# LIMO 호스트에서 Jazzy 컨테이너 두 개를 만들고 켜고 끈다. 호스트에는 아무것도 설치·수정하지 않는다.
#   limo_jazzy : 바퀴·라이다·카메라·EKF·rosbridge 9091 (limo_jazzy_bringup)
#   ts_apps    : 우리 프로그램 — 자율 실행기 ts_demo, 안전 이동 safe_move, 음성 ts_voice (같은 이미지, 코드는 호스트 폴더 연결)
# 팔 컨테이너(open_manipulator, physical_ai_server)는 건드리지 않는다 (limo_boot.sh 가 켬). 9092 도 그쪽 것.
#
# 센서:   host-status | host-stop | create | up [launch 인자...] | down | status | log [줄] | check [초] [--arm] | remove
#         rb-up | rb-down | rb-log [줄]   센서 rosbridge 9091 (up 이 같이 켬). 허용 목록 limo_jazzy_bringup/config/rosbridge_9091.yaml
# 프로그램: apps-create | apps-remove | apps-status
#         voice-up | voice-down | voice-log [줄]
#         app-bridge-up | app-bridge-down | app-bridge-log [줄]   휴대폰 리모컨 앱 전용 rosbridge 9093 (허용 목록 apps/rosbridge_app.yaml)
#         loc-up | loc-down | loc-log [줄]    위치 추정 ts_localizer (map->odom, /initialpose) + Nav2 다리 ts_nav_bridge (늘 켬)
#         bt-up | bt-down | bt-log [줄]   자리 세팅 BT (~/ts_demo/bt, 태블릿 주문을 받아 LIMO 혼자. 진짜 팔 다리 ts_arm_bt_bridge 를 같이 켬.
#                                         ARM_OFF=1 = 팔 끔 (주행만), SKIP_PICK=1 = 집기·놓기 건너뜀 (scan 은 함), MOCK=1 = 흉내 팔 서버 (다리 대신),
#                                         TS_ITEMS=cup,plate = 물건 고르기 (기본 4개), TS_REPLAN=0 = 리플랜 끔)
#         nav2-up | nav2-down | nav2-log [줄] Nav2 (~/ts_demo/nav2/nav2_demo.launch.py, /goal_pose·Nav2 패널 표준 입구)
#         demo <demo.sh 인자...>     예: demo check / demo dry --items plate / demo live --steps holder / demo stop / demo log
#         move turn <도> | move drive <m> [속도] [self_r]     (safe_move, 닫힌 고리 + 장애물 정지)
# 점검:   host-ros      호스트에 남은 ROS 프로그램 (0 개여야 끝 상태)
#         ros-env       지금 통신 설정과 팔 드라이버 설정 비교
#         load [초]     CPU·메모리 (docker stats, tegrastats, free)
#         boot          부팅 자동 시작용 (limo_boot.sh 끝에서 부름): 호스트 센서가 장치를 안 잡았을 때만
#                       센서(arm_tf:=true) -> 위치 추정 -> Nav2 -> 음성 -> 앱 rosbridge 순서로 켬 (실행기는 사람이 켬)
#
# 설정 파일 (있으면 읽음): ~/limo_jazzy/limo_jazzy.env   예)
#   LIMO_BASE_DEV=/dev/ttyTHS1
#   TS_ROS_DOMAIN_ID=0
#   LIMO_LIDAR_DEV=/dev/serial/by-id/usb-Silicon_Labs_CP2102_..._0001-if00-port0     # 번호(/dev/ttyUSB0) 대신 by-id (호스트 실측 11/19)
#   (바퀴: 호스트 udev 이름 /dev/ttylimo -> ttyTHS1 과 같은 장치. 기본값 그대로 두면 됨)
# 환경 변수:
#   LIMO_BASE_DEV   바퀴 직렬 장치 (기본 /dev/ttyTHS1 = 호스트 udev ttylimo 의 실제 장치, 460800 은 소스 고정)
#   LIMO_LIDAR_DEV  라이다 장치 (기본 /dev/ydlidar). /dev/ttyUSB* 번호는 거부 -> /dev/serial/by-id/...
#   DEV_MODE        devices(기본) | privileged(모든 /dev, 카메라가 안 잡힐 때만)
#   TS_ROS_DOMAIN_ID 기본 0 (팔과 같게). 우리 두 컨테이너의 ROS_DOMAIN_ID. 팀 전용 번호로 바꿀 때 env 에 한 줄 (문서 12절)
#   TS_DESKTOP_DDS  1 이면 데스크탑이 DDS 로 직접 붙는 옛 방식 (RViz ROS_STATIC_PEERS, 문서 13절). 기본 0 = 켜지 않음.
#                    1 일 때만 NET_SCOPE=subnet 으로 바뀌고 TS_STATIC_PEERS 가 쓰인다 (와이파이 의존, LIMO 안 통신도 와이파이를 탐).
#   TS_STATIC_PEERS  데스크탑 Tailscale IP (';' 로 여럿). TS_DESKTOP_DDS=1 일 때만 ROS_STATIC_PEERS 로 넣는다. 아니면 무시하고 경고.
#   BOOT_NAV2        1 이면 boot 가 Nav2 도 켬 (기본 1: 11/25 리드, 실행기 대신 BT + Nav2 도킹으로 LIMO 혼자 돌게. 0 이면 nav2-up 으로만)
#   BOOT_BT          1 이면 boot 가 Nav2 다음에 자리 세팅 BT 도 켬 (기본 1, 11/25 리드: LIMO 혼자)
#   NAV2_DOCKING     1 이면 Nav2 를 도킹 서버·자리 찾기 노드와 함께 켬 (기본 1, BT 의 Dock 이 씀)
#   BOOT_UP_ARGS     boot 가 센서 launch 에 주는 인자 (기본 'arm_tf:=true': base_link->world 로 팔 TF 를 한 나무로. 팔 높이 0.06 m 확인 필요)
#   RMW_IMPLEMENTATION 기본 rmw_fastrtps_cpp
#   NET_SCOPE       local(기본, 11/23 밤 근본 해결) | lo | subnet (lo·subnet 은 비상용)
#                   local  = Jazzy 표준 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST (공유 메모리 + 루프백). 모든 ROS 컨테이너가
#                            --ipc host(같은 /dev/shm) + 같은 사용자(root) 여야 한다. 와이파이·IP 와 무관, 중계 프로그램 없음.
#                            11/23 데스크탑 재현 (컨테이너 둘, 도메인 79): ipc host+root/root 61 개, ipc host+uid1000/1000 61 개,
#                            ipc host+root/1000 0 개, ipc 따로+root/root 0 개, umask 000 도 0 개 -> 11/19 "LOCALHOST 0 개" 는 ipc·사용자 때문
#                            팔 컨테이너(open_manipulator)는 ipc host·root 라 그대로, physical_ai_server 는 ipc host 로 다시 만든다 (문서 9-5)
#                   lo     = Fast DDS XML(fastdds_localhost_udp.xml): 루프백(127.0.0.1) UDP 만 (공유 메모리 끔). LIMO 안 컨테이너끼리 통신이
#                            와이파이·Tailscale 인터페이스와 무관해진다 (와이파이를 바꾸거나 끊겨도 odom·팔 상태가 안 끊김). 팔 쪽도 같은 XML (limo_boot.sh)
#                   subnet = SUBNET + UDPv4: 와이파이 인터페이스에 붙어서 와이파이가 바뀌면 컨테이너끼리 DDS 가 깨졌다 (11/23 실물)
#                   ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 는 쓰지 않는다: rmw_fastrtps 가 공유 메모리(/dev/shm)를 켜서 컨테이너끼리 0 개
#                   (11/19 실물, 11/23 데스크탑 컨테이너 둘 재현: XML 이 있어도 LOCALHOST 면 0 개). XML + SUBNET + UDPv4 는 받음
#   ROS_AUTOMATIC_DISCOVERY_RANGE 기본 SUBNET (XML 이 인터페이스를 127.0.0.1 로 묶으므로 이 값은 와이파이와 무관. LOCALHOST 로 바꾸지 말 것)
#   FASTDDS_BUILTIN_TRANSPORTS 기본 UDPv4 (공유 메모리 끔)
#   TS_VOICE_SRC (기본 ~/table_setting_ws/src/ts_voice)  TS_VOICE_DIR (기본 ~/.local/share/ts_voice)
#   TS_VOICE_CARDS (기본 'GeneralPlus,USB PnP Audio Device')
#   APP_PORT (기본 9093) 앱 전용 rosbridge 포트. 9091 = 센서 컨테이너(모든 토픽, 개발용), 9092 = 팔
#   IMAGE (기본 limo-jazzy:0.2)  NAME (기본 limo_jazzy)  APPS (기본 ts_apps)
#   LOCAL=1  docker 없이 이 컴퓨터에서 바로 실행 (데스크탑 시험용: demo·move·voice-up)
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
SELF="$HERE/$(basename "$0")"   # 자기 자신 다시 부르기: "$0" 은 `bash limo_jazzy.sh` 처럼 상대 이름이면 PATH 에서 못 찾음 (11-19 실물), 실행 권한도 필요 없게 bash 로
ENVF=${LIMO_JAZZY_ENV:-$HERE/../limo_jazzy.env}
# shellcheck disable=SC1090
[ -f "$ENVF" ] && . "$ENVF"
IMAGE=${IMAGE:-limo-jazzy:0.2}
NAME=${NAME:-limo_jazzy}
APPS=${APPS:-ts_apps}
LIMO_BASE_DEV=${LIMO_BASE_DEV:-/dev/ttyTHS1}
LIMO_LIDAR_DEV=${LIMO_LIDAR_DEV:-/dev/ydlidar}
DEV_MODE=${DEV_MODE:-devices}
# 팀 전용 도메인으로 바꿀 때 이 값 하나만 바꾼다 (limo_jazzy.env 의 TS_ROS_DOMAIN_ID). 두 컨테이너의 모든 docker run·exec 에 들어감.
# 호스트 셸의 ROS_DOMAIN_ID 는 일부러 안 읽는다 (~/.bashrc 등에 남은 값이 섞이지 않게). 팔 쪽과 같은 날 같이 바꾼다 (문서 12절)
DOMAIN=${TS_ROS_DOMAIN_ID:-0}
RMW=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
NET_SCOPE=${NET_SCOPE:-local}
if [ "$NET_SCOPE" = local ]; then RANGE=LOCALHOST; FDDS=""          # 공유 메모리를 써야 하므로 전송을 UDPv4 로 묶지 않음
else RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}; FDDS=${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}; fi
PEERS=${TS_STATIC_PEERS:-}       # 데스크탑 Tailscale IP (ROS_STATIC_PEERS, Jazzy 공식 'Improved Dynamic Discovery')
if [ "${TS_DESKTOP_DDS:-0}" = 1 ]; then NET_SCOPE=subnet   # 데스크탑 DDS 직접 연결은 루프백 XML 과 같이 못 쓴다 (127.0.0.1 만 열려 있어서)
elif [ -n "$PEERS" ]; then echo "경고: TS_STATIC_PEERS 는 TS_DESKTOP_DDS=1 일 때만 쓴다 (기본은 루프백 전용, 데스크탑은 rosbridge) -> 무시" >&2; PEERS=""
fi
DDS_XML_HOST=$HERE/fastdds_localhost_udp.xml          # 호스트 파일 (컨테이너에 읽기 전용으로 연결)
DDS_XML=/etc/limo_jazzy/fastdds_localhost_udp.xml      # 컨테이너 안 경로
[ "${LOCAL:-0}" = 1 ] && DDS_XML=$DDS_XML_HOST
XMLV=${DDS_XML}; [ "$NET_SCOPE" = lo ] || XMLV=""
TS_VOICE_SRC=${TS_VOICE_SRC:-$HOME/table_setting_ws/src/ts_voice}
TS_VOICE_DIR=${TS_VOICE_DIR:-$HOME/.local/share/ts_voice}
TS_VOICE_CARDS=${TS_VOICE_CARDS:-GeneralPlus,USB PnP Audio Device}
APP_PORT=${APP_PORT:-9093}
APP_YAML=$HERE/../apps/rosbridge_app.yaml
TS_DEMO_DIR=${TS_DEMO_DIR:-$HOME/ts_demo}
BOOT_UP_ARGS=${BOOT_UP_ARGS:-arm_tf:=true}
BOOT_NAV2=${BOOT_NAV2:-1}
NAV2_DOCKING=${NAV2_DOCKING:-1}
BOOT_BT=${BOOT_BT:-1}
RB_PORT=${RB_PORT:-9091}
RB_YAML=$HERE/../limo_jazzy_bringup/config/rosbridge_9091.yaml
SRC='source /opt/ros/jazzy/setup.bash && source /root/limo_jazzy_ws/install/setup.bash'
ASRC='source /opt/ros/jazzy/setup.bash'
say() { echo "$(date '+%T') $*"; }
# 모든 docker exec 에 같은 통신 설정을 넣는다 (컨테이너를 만들 때 값과 달라도 이 값이 이김)
ROSENV=(-e ROS_DOMAIN_ID="$DOMAIN" -e RMW_IMPLEMENTATION="$RMW" -e ROS_AUTOMATIC_DISCOVERY_RANGE="$RANGE")
[ -n "$FDDS" ] && ROSENV+=(-e FASTDDS_BUILTIN_TRANSPORTS="$FDDS")
# 빈 값으로 넣으면 Fast DDS 가 "XMLPARSER Error realpath failed" 를 찍는다 -> lo 일 때만 넣는다
[ -n "$XMLV" ] && ROSENV+=(-e FASTRTPS_DEFAULT_PROFILES_FILE="$XMLV")
[ -n "$PEERS" ] && ROSENV+=(-e ROS_STATIC_PEERS="$PEERS")
XMLMNT=(-v "$DDS_XML_HOST:/etc/limo_jazzy/fastdds_localhost_udp.xml:ro")

# ts_apps 안에서 명령 (LOCAL=1 이면 이 컴퓨터에서 같은 환경으로)
# 11/26 실물: bt-down 이 TERM 뒤 살아 있는 BT 를 두고 pid 파일만 지워서, BT 3 개가 같이 /ts/order 를 받아
# 서로 Nav2 목표를 덮어썼다 (GoTo 상태 6 반복). 그래서 pid 그룹을 INT → TERM → KILL 로 끄고,
# 손으로 띄운 것까지 BT·다리·흉내 서버를 이름으로 모두 찾아 끈다. bt-up 도 시작 전에 이걸 돌린다.
# 11/26: nav2-up·bt-up 이 로그를 덮어써 실패 순간 로그가 사라졌다 -> 켜기 전에 옛 로그를 시각 붙여 옮기고 최근 5 개만 둔다.
LOGROT='rot(){ for f in "$@"; do [ -s "$f" ] && mv "$f" "${f%.log}_$(date +%m%d_%H%M%S).log"; ls -t "${f%.log}"_*.log 2>/dev/null | tail -n +6 | xargs -r rm -f; done; }'
BT_REAP='p=$(cat /tmp/ts_bt.pid 2>/dev/null)
if [ -n "$p" ]; then
  kill -INT -- -$p 2>/dev/null
  for i in $(seq 20); do kill -0 -- -$p 2>/dev/null || break; sleep 0.5; done
  kill -0 -- -$p 2>/dev/null && { kill -TERM -- -$p 2>/dev/null; sleep 2; }
  kill -0 -- -$p 2>/dev/null && { kill -KILL -- -$p 2>/dev/null; echo "BT 가 INT·TERM 에 안 죽어 KILL"; }
fi
rm -f /tmp/ts_bt.pid
left=$(pgrep -f "[m]ain.py --config=scenarios/table_setting|[t]s_arm_bt_bridge.py|[m]ock_servers.py|[r]un_bt_limo.sh")
if [ -n "$left" ]; then
  kill -TERM $left 2>/dev/null; sleep 2
  for q in $left; do kill -0 $q 2>/dev/null && kill -KILL $q 2>/dev/null; done
  echo "남은 BT 프로세스 $(echo $left | wc -w) 개 정리 (PID $(echo $left))"
fi'
in_apps() {
  if [ "${LOCAL:-0}" = 1 ]; then
    env ROS_DOMAIN_ID="$DOMAIN" RMW_IMPLEMENTATION="$RMW" ROS_AUTOMATIC_DISCOVERY_RANGE="$RANGE" \
        ${FDDS:+FASTDDS_BUILTIN_TRANSPORTS="$FDDS"} ${XMLV:+FASTRTPS_DEFAULT_PROFILES_FILE="$XMLV"} ${PEERS:+ROS_STATIC_PEERS="$PEERS"} TS_APPS_DIR="$HERE/../apps" PYTHONPATH="$TS_VOICE_SRC:${PYTHONPATH:-}" bash -c "unset ROS_LOCALHOST_ONLY; $1"
  else
    docker start "$APPS" >/dev/null || { say "$APPS 컨테이너 없음 -> apps-create"; return 2; }
    docker exec -i "${ROSENV[@]}" -e TS_APPS_DIR=/opt/ts_apps "$APPS" bash -c "unset ROS_LOCALHOST_ONLY; $1"
  fi
}

# 호스트에서 도는(컨테이너가 아닌) 바퀴·센서 프로세스. 컨테이너 안 프로세스는 cgroup 에 docker 가 있어 뺀다.
host_pids() {
  for p in $(pgrep -f 'teleop_launch.py|limo_base|ydlidar_ros2_driver_node|component_container|ekf_node|rosbridge_websocket' 2>/dev/null); do
    grep -q -E 'docker|containerd' /proc/$p/cgroup 2>/dev/null && continue
    [ "$p" = "$$" ] && continue
    echo "$p"
  done
}

# 호스트에 남은 ROS 프로그램 전부 (센서 + 우리 프로그램 + 아무 ros2 명령). 셸(bash 등)은 ROS 를 source 만 한 것이라 따로 센다.
host_ros() {
  for d in /proc/[0-9]*; do
    p=${d#/proc/}
    [ "$p" = "$$" ] || [ "$p" = "$BASHPID" ] && continue
    grep -q -E 'docker|containerd' "$d/cgroup" 2>/dev/null && continue
    cmd=$(tr "\0" " " 2>/dev/null < "$d/cmdline") || continue
    [ -z "$cmd" ] && continue
    case "$cmd" in *limo_jazzy.sh*) continue ;; esac
    # ROS 프로그램 = ROS 라이브러리(librcl)를 실제로 올린 프로세스, 또는 이름이 우리 프로그램·ros2 명령인 것
    if grep -q -E 'librcl\.so|librmw' "$d/maps" 2>/dev/null \
       || echo "$cmd" | grep -q -E 'ros2 |launch\.py|rosbridge|demo_runner|safe_move|say_node|ts_voice|lidar_align|align_station|arm_cli'; then
      echo "ros $p $(echo "$cmd" | cut -c1-150)"
    elif tr "\0" "\n" 2>/dev/null < "$d/environ" | grep -q '^AMENT_PREFIX_PATH='; then
      echo "shell $p $(cat "$d/comm" 2>/dev/null)"
    fi
  done
}

# 라이다 장치가 팔 장치(U2D2·OpenRB)와 같은 것이면 거부. 번호 이름(/dev/ttyUSB*·ttyACM*)도 거부 (USB 꽂는 순서로 바뀜)
check_lidar_dev() {
  case "$LIMO_LIDAR_DEV" in
    /dev/ttyUSB*|/dev/ttyACM*) say "라이다를 번호($LIMO_LIDAR_DEV)로 주지 않는다 -> /dev/serial/by-id/... (ls -l /dev/serial/by-id)"; return 2 ;;
  esac
  real=$(readlink -f "$LIMO_LIDAR_DEV")
  for a in /dev/serial/by-id/*; do
    [ -e "$a" ] || continue
    echo "$a" | grep -q -i -E 'ROBOTIS|OpenRB|U2D2|FTDI|FT232|OpenCR' || continue
    if [ "$(readlink -f "$a")" = "$real" ]; then say "라이다 장치 $LIMO_LIDAR_DEV 가 팔 장치 $a 와 같음 -> 거부"; return 2; fi
  done
  return 0
}

port_busy() { ss -ltn 2>/dev/null | awk '{print $4}' | grep -q -E "[:.]$1\$"; }

# 앱 rosbridge 가 웹소켓으로 답하는지 (HTTP 101). 호스트 bash 만 씀 (호스트에 아무것도 안 깖)
app_bridge_ok() { ws_ok "$APP_PORT"; }
ws_ok() {
  exec 3<>"/dev/tcp/127.0.0.1/$1" 2>/dev/null || return 1
  printf 'GET / HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n' >&3
  local line=""; read -r -t 3 line <&3; exec 3>&-
  echo "$line" | grep -q ' 101 '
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
    # ros2 launch 프로세스 자체에 보낸다. 감싼 셸(`bash -c "... ros2 launch ..."`)은 cmdline 에 같은 글자가 있지만
    # 자식이 끝날 때까지 SIGINT 를 미뤄서 아무 일도 안 일어난다 (11-19 LIMO 실물: 20 s 동안 그대로)
    lp=$(for p in $(host_pids); do tr '\0' ' ' < /proc/$p/cmdline | grep -q -E 'ros2 launch .*teleop_launch\.py' \
           && [ "$(cat /proc/$p/comm 2>/dev/null)" != bash ] && echo $p; done | head -1)
    if [ -z "$lp" ]; then say "호스트 teleop_launch 없음"; else
      say "호스트 teleop_launch PID $lp 에 SIGINT"; kill -INT "$lp"
      for _ in $(seq 20); do [ -d /proc/$lp ] || break; sleep 1; done
      [ -d /proc/$lp ] && say "아직 살아 있음 -> 그 터미널에서 Ctrl+C 한 번 더, 또는 kill -INT $lp"
    fi
    left=$(host_pids); [ -n "$left" ] && { say "남은 호스트 프로세스: $left (따로 켠 rosbridge 9091 등. 확인 뒤 PID 로 끈다)"; exit 1; }
    say "호스트 센서 프로세스 모두 꺼짐"; exit 0 ;;
  host-ros)
    out=$(host_ros)
    sh=$(echo "$out" | grep '^shell ' || true); ros=$(echo "$out" | grep '^ros ' || true)
    [ -n "$sh" ] && { say "ROS 환경 변수만 가진 프로세스 (ROS 라이브러리 안 씀, 참고):"; echo "$sh" | sed 's/^shell /  /'; }
    if [ -z "$ros" ]; then say "PASS 호스트에 남은 ROS 프로그램 0 개"; exit 0; fi
    say "FAIL 호스트에 남은 ROS 프로그램 $(echo "$ros" | wc -l) 개 (Jazzy 컨테이너로 옮기거나 PID 로 끈다):"
    echo "$ros" | sed 's/^ros /  /'; exit 1 ;;
  ros-env)
    echo "우리 컨테이너: ROS_DOMAIN_ID=$DOMAIN RMW=$RMW NET_SCOPE=$NET_SCOPE (XML ${XMLV:-없음}) ROS_AUTOMATIC_DISCOVERY_RANGE=$RANGE FASTDDS_BUILTIN_TRANSPORTS=$FDDS"
    echo -n "팔 드라이버(open_manipulator ros2_control_node): "
    docker exec open_manipulator bash -c 'p=$(pgrep -f ros2_control_node | head -1); [ -n "$p" ] && tr "\0" "\n" < /proc/$p/environ | grep -E "^(ROS_DOMAIN_ID|RMW_IMPLEMENTATION|ROS_AUTOMATIC_DISCOVERY_RANGE|ROS_LOCALHOST_ONLY|FASTDDS_BUILTIN_TRANSPORTS)=" | tr "\n" " " || echo "안 켜짐"' 2>/dev/null || echo "(컨테이너 없음)"
    echo
    echo -n "팔 드라이버 FASTRTPS_DEFAULT_PROFILES_FILE: "
    docker exec open_manipulator bash -c 'p=$(pgrep -f ros2_control_node | head -1); [ -n "$p" ] && tr "\0" "\n" < /proc/$p/environ | sed -n "s/^FASTRTPS_DEFAULT_PROFILES_FILE=//p" | grep . || echo "(없음 -> 팔이 와이파이 인터페이스를 탐, restart-arm 필요)"' 2>/dev/null
    [ -n "$XMLV" ] && for c in "$NAME" "$APPS"; do docker exec "$c" test -f "$DDS_XML" 2>/dev/null && echo "$c: XML 있음" || echo "$c: XML 없음 또는 컨테이너 없음 (옛 컨테이너면 remove 후 create)"; done
    echo "-> 도메인·RMW·XML 이 팔과 같아야 루프백으로 통한다 (LOCALHOST 범위는 컨테이너끼리 0 개, 문서 9-5)." ;;
  create)
    docker inspect "$NAME" >/dev/null 2>&1 && { say "$NAME 이미 있음 (지우려면 remove)"; exit 0; }
    devs=()
    if [ "$DEV_MODE" = privileged ]; then
      say "경고: privileged = 모든 /dev (팔 U2D2·손목 카메라도 보임). 우리 노드는 그 장치를 열지 않지만 카메라 문제 풀 때만 쓴다"
      devs=(--privileged -v /dev:/dev)
    else
      [ -e "$LIMO_BASE_DEV" ] || { say "바퀴 장치 $LIMO_BASE_DEV 없음 (LIMO_BASE_DEV 로 지정)"; exit 2; }
      [ -e "$LIMO_LIDAR_DEV" ] || { say "라이다 장치 $LIMO_LIDAR_DEV 없음 (LIMO_LIDAR_DEV 로 지정, ls -l /dev/serial/by-id)"; exit 2; }
      check_lidar_dev || exit 2
      # 바퀴: 컨테이너 안에서도 같은 이름 (launch base_port 는 /dev 뒤 이름). 라이다: 컨테이너 안 /dev/ydlidar (config/ydlidar_limo.yaml)
      # 카메라(Orbbec, libusb): USB 버스 + 문자 장치 189(usb). /dev/video* 는 넘기지 않는다 (손목 카메라는 physical_ai_server 것)
      devs=(--device "$(readlink -f "$LIMO_BASE_DEV"):$LIMO_BASE_DEV"
            --device "$(readlink -f "$LIMO_LIDAR_DEV"):/dev/ydlidar"
            -v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule 'c 189:* rmw' -v /run/udev:/run/udev:ro)
    fi
    devs+=(--ipc host)   # NET_SCOPE=local: 팔·앱 컨테이너와 같은 /dev/shm (공유 메모리 DDS)
    # --init: PID 1 이 좀비를 거둬서 kill -0 이 끝난 launch 를 살아 있다고 보지 않게 (sleep infinity 는 안 거둠, 11-19 실물)
    docker run -d --init --name "$NAME" --restart no --network host "${ROSENV[@]}" "${XMLMNT[@]}" \
      -e LIMO_BASE_PORT="${LIMO_BASE_DEV#/dev/}" -v /etc/localtime:/etc/localtime:ro \
      "${devs[@]}" "$IMAGE" sleep infinity && say "$NAME 만듦 ($DEV_MODE, domain $DOMAIN, NET_SCOPE $NET_SCOPE, $RMW)" ;;
  up)
    shift
    docker start "$NAME" >/dev/null || exit 2
    pids=$(host_pids); [ -n "$pids" ] && { say "호스트 센서 프로세스가 아직 있음: $pids -> host-stop 먼저"; exit 3; }
    if docker exec "$NAME" bash -c '[ -s /tmp/bringup.pid ] && kill -0 $(cat /tmp/bringup.pid) 2>/dev/null'; then say "이미 켜져 있음"; exit 0; fi
    # rosbridge 9091 은 launch 밖에서 따로 켠다 (rb-up: 허용 목록 yaml 을 이미지 다시 빌드 없이 바꾸고, 9091 만 다시 켤 수 있게)
    want_rb=1; echo " $* " | grep -q ' rosbridge:=false ' && want_rb=0
    if [ $want_rb = 1 ] && port_busy "$RB_PORT"; then
      say "포트 $RB_PORT 를 이미 누가 씀 (호스트 rosbridge?) -> 그것을 PID 로 끄거나 rosbridge:=false"; ss -ltnp 2>/dev/null | grep ":$RB_PORT "; exit 3
    fi
    # `A && B &` 로 쓰면 목록 전체가 서브셸로 가서 $! 가 그 셸(나중에 좀비)이 된다 -> down 이 launch 를 못 끄던 문제 (11-19 실물).
    # 중괄호 안에서 setsid 만 뒤로 보내야 $! = ros2 launch PID.
    # env --default-signal=INT: 셸이 & 로 뒤에 보낸 프로그램은 SIGINT 가 "무시" 로 물려받아져 launch 가 Ctrl+C(SIGINT)를 못 받았다 (11-19 실물)
    docker exec "${ROSENV[@]}" "$NAME" bash -c "$SRC && { setsid nohup env --default-signal=INT ros2 launch limo_jazzy_bringup limo_jazzy_bringup.launch.py base_port:=\$LIMO_BASE_PORT $* rosbridge:=false > /tmp/bringup.log 2>&1 < /dev/null & echo \$! > /tmp/bringup.pid; }"
    sleep 8; [ $want_rb = 1 ] && bash "$SELF" rb-up; bash "$SELF" status ;;
  rb-up)
    # 센서 rosbridge 9091 (데스크탑 RViz 중계·디버그). 허용 목록 = limo_jazzy_bringup/config/rosbridge_9091.yaml (보내기는 우리 명령 토픽만)
    docker exec "$NAME" bash -c 'p=$(cat /tmp/rb9091.pid 2>/dev/null); [ -n "$p" ] && kill -0 $p 2>/dev/null' && { say "rosbridge $RB_PORT 이미 켜져 있음"; exit 0; }
    port_busy "$RB_PORT" && { say "포트 $RB_PORT 를 이미 누가 씀 -> 확인 뒤 PID 로 끈다"; ss -ltnp 2>/dev/null | grep ":$RB_PORT "; exit 3; }
    docker cp "$RB_YAML" "$NAME:/tmp/rosbridge_9091.yaml" >/dev/null || { say "$RB_YAML 을 컨테이너에 못 넣음"; exit 2; }
    docker exec "${ROSENV[@]}" "$NAME" bash -c "$SRC && { setsid nohup env --default-signal=INT ros2 run rosbridge_server rosbridge_websocket --ros-args --params-file /tmp/rosbridge_9091.yaml -p port:=$RB_PORT > /tmp/rb9091.log 2>&1 < /dev/null & echo \$! > /tmp/rb9091.pid; }
      for i in \$(seq 30); do grep -q 'started on port' /tmp/rb9091.log && break; sleep 0.3; done"
    ws_ok "$RB_PORT" && say "rosbridge $RB_PORT 켜짐 (보내기 허용: $(grep -E '^ *topics_pub_glob' "$RB_YAML" | cut -d'"' -f2))" || { say "rosbridge $RB_PORT 응답 없음 -> rb-log"; exit 2; } ;;
  rb-down)
    docker exec "$NAME" bash -c 'p=$(cat /tmp/rb9091.pid 2>/dev/null); [ -z "$p" ] && exit 0
      kill -INT -- -$p 2>/dev/null; for i in $(seq 20); do kill -0 -- -$p 2>/dev/null || { rm -f /tmp/rb9091.pid; exit 0; }; sleep 0.25; done
      kill -KILL -- -$p 2>/dev/null; rm -f /tmp/rb9091.pid' && say "rosbridge $RB_PORT 꺼짐" ;;
  rb-log)
    docker exec "$NAME" tail -n "${2:-40}" /tmp/rb9091.log ;;
  down)
    bash "$SELF" rb-down >/dev/null 2>&1
    # 터미널 Ctrl+C 처럼 프로세스 묶음 전체(launch + 노드들, setsid 로 만든 묶음)에 SIGINT. launch 하나에만 보내면
    # launch 만 끝나고 노드들이 남았다 (11-19 실물). 묶음이 다 끝날 때까지 기다린다 (컨테이너는 --init 이라 좀비가 안 남음)
    docker exec "$NAME" bash -c 'p=$(cat /tmp/bringup.pid 2>/dev/null); [ -z "$p" ] && exit 0
      kill -INT -- -$p 2>/dev/null; for i in $(seq 15); do kill -0 -- -$p 2>/dev/null || exit 0; sleep 1; done
      kill -TERM -- -$p 2>/dev/null; sleep 5; kill -0 -- -$p 2>/dev/null && kill -KILL -- -$p 2>/dev/null; exit 1' \
      && say "꺼짐" || say "15 s 안에 안 꺼져 SIGTERM(그래도 남으면 SIGKILL) 보냄" ;;
  status)
    docker ps -a --filter "name=^${NAME}$" --format '{{.Names}} {{.Status}}'
    docker exec "${ROSENV[@]}" "$NAME" bash -c "$SRC && p=\$(cat /tmp/bringup.pid 2>/dev/null); kill -0 \$p 2>/dev/null && echo \"bringup PID \$p 살아 있음\" || echo 'bringup 꺼짐'; ros2 node list --no-daemon 2>/dev/null" ;;
  log)
    docker exec "$NAME" tail -n "${2:-60}" /tmp/bringup.log ;;
  check)
    shift; docker exec "${ROSENV[@]}" "$NAME" bash -c "$SRC && python3 /root/limo_jazzy_tools/check_limo_topics.py $*"; rc=$?
    if app_bridge_ok; then say "앱 rosbridge $APP_PORT: 웹소켓 응답 OK"
    else say "앱 rosbridge $APP_PORT: 응답 없음 (app-bridge-up 으로 켬. 앱이 안 붙음)"; [ $rc = 0 ] && rc=4; fi
    exit $rc ;;
  remove)
    bash "$SELF" down >/dev/null 2>&1; docker rm -f "$NAME" && say "$NAME 지움 (이미지 $IMAGE 는 남김)" ;;

  # ---------------------------------------------------------------- 우리 프로그램 (ts_apps)
  apps-create)
    docker inspect "$APPS" >/dev/null 2>&1 && { say "$APPS 이미 있음 (지우려면 apps-remove)"; exit 0; }
    mkdir -p "$HOME/ts_demo" "$HOME/.config/ts_demo" "$HOME/.config/ts_lidar"
    mnt=(-v "$HOME/ts_demo:$HOME/ts_demo" -v "$HOME/.config/ts_demo:$HOME/.config/ts_demo" -v "$HOME/.config/ts_lidar:$HOME/.config/ts_lidar")
    [ -d "$TS_VOICE_SRC" ] && mnt+=(-v "$TS_VOICE_SRC:/opt/ts_voice_src/ts_voice_pkg:ro") || say "음성 소스 $TS_VOICE_SRC 없음 (음성 없이 만듦)"
    [ -d "$TS_VOICE_DIR" ] && mnt+=(-v "$TS_VOICE_DIR:$TS_VOICE_DIR:ro") || say "음성 파일 $TS_VOICE_DIR 없음"
    snd=()
    if [ -d /dev/snd ]; then
      # 소리: /dev/snd + 호스트 audio 그룹 번호. 카드 이름(/proc/asound/cards)은 docker 가 기본으로 가리므로(moby oci MaskedPaths)
      # systempaths=unconfined 로 보이게 한다 -> ts_voice 가 번호 대신 이름으로 스피커 두 대를 찾는다 (문서 9-4, 대안 포함)
      snd=(--device /dev/snd --group-add "$(getent group audio | cut -d: -f3)" --security-opt systempaths=unconfined)
    else say "/dev/snd 없음 (소리 없이 만듦)"; fi
    # root 로 돈다 (11/23 밤): 공유 메모리 DDS 는 사용자가 같아야 통한다 (팔 컨테이너가 root). 경로는 호스트와 같게 ($HOME/...)
    # 그래서 새로 생기는 로그·기록 파일 주인은 root 가 된다 (wego 는 읽기 가능). 옛 방식은 APPS_USER="$(id -u):$(id -g)"
    docker run -d --init --name "$APPS" --restart no --network host --ipc host "${ROSENV[@]}" "${XMLMNT[@]}" \
      --user "${APPS_USER:-0:0}" -e HOME="$HOME" -e ROS_LOG_DIR=/tmp/ros_log -e TS_NAV_DIR="$HOME/ts_demo/nav" \
      -e PYTHONPATH=/opt/ts_voice_src/ts_voice_pkg -v /etc/localtime:/etc/localtime:ro \
      "${mnt[@]}" "${snd[@]}" "$IMAGE" sleep infinity && say "$APPS 만듦 (user ${APPS_USER:-0:0}, domain $DOMAIN, NET_SCOPE $NET_SCOPE)" ;;
  apps-remove)
    bash "$SELF" app-bridge-down >/dev/null 2>&1; bash "$SELF" voice-down >/dev/null 2>&1; bash "$SELF" demo stop >/dev/null 2>&1; docker rm -f "$APPS" && say "$APPS 지움" ;;
  apps-status)
    docker ps -a --filter "name=^${APPS}$" --format '{{.Names}} {{.Status}}'
    in_apps 'for f in /tmp/ts_voice.pid /tmp/ts_demo_runner.pid; do p=$(cat $f 2>/dev/null); kill -0 $p 2>/dev/null && echo "$f PID $p 살아 있음" || echo "$f 꺼짐"; done; cat /proc/asound/cards 2>&1 | grep -E "^ ?[0-9]" ; id' ;;
  voice-up)
    # ts_voice 는 빌드 없이 소스 폴더를 PYTHONPATH 로 쓴다 (ament_python, 진입점 say_node:main). 호스트 install/ (Humble) 은 안 씀
    in_apps "[ -s /tmp/ts_voice.pid ] && kill -0 \$(cat /tmp/ts_voice.pid) 2>/dev/null && { echo '이미 켜져 있음'; exit 0; }
      source /opt/ros/jazzy/setup.bash
      setsid nohup env --default-signal=INT python3 -u -c 'from ts_voice.say_node import main; main()' --ros-args \
        -p voice_dir:=$(printf %q "$TS_VOICE_DIR") -p alsa_card_name:=$(printf %q "$TS_VOICE_CARDS") ${TS_VOICE_ARGS:-} > /tmp/ts_voice.log 2>&1 < /dev/null & echo \$! > /tmp/ts_voice.pid
      sleep 3; tail -n 5 /tmp/ts_voice.log" ;;
  voice-down)
    in_apps 'p=$(cat /tmp/ts_voice.pid 2>/dev/null); [ -n "$p" ] && kill -INT $p 2>/dev/null; for i in $(seq 5); do kill -0 $p 2>/dev/null || { echo 꺼짐; exit 0; }; sleep 1; done; kill -TERM $p; echo "SIGTERM"' ;;
  voice-log)
    in_apps "tail -n ${2:-40} /tmp/ts_voice.log" ;;
  app-bridge-up)
    # 휴대폰 리모컨 앱 전용 rosbridge. 허용 목록(apps/rosbridge_app.yaml) 밖은 모두 막힘
    # pid 만 보면 재부팅 뒤 남은 pid 파일 번호가 다른 프로세스와 겹쳐 '이미 켜져 있음' 으로 속는다 (11/25: 태블릿 연결 안 됨). 포트도 열려 있어야 켜진 것
    in_apps "p=\$(cat /tmp/ts_app_bridge.pid 2>/dev/null); [ -n \"\$p\" ] && kill -0 \$p 2>/dev/null" && port_busy "$APP_PORT" && { say "이미 켜져 있음 (포트 $APP_PORT)"; exit 0; }
    port_busy "$APP_PORT" && { say "포트 $APP_PORT 를 이미 누가 씀 -> 확인 뒤 PID 로 끈다"; ss -ltnp 2>/dev/null | grep ":$APP_PORT "; exit 3; }
    # 허용 목록 = apps/rosbridge_app.yaml (호스트 파일을 컨테이너 /tmp 에 넣어 --params-file). 이미지 다시 빌드 없이 down -> up 으로 바뀜
    docker cp "$APP_YAML" "$APPS:/tmp/rosbridge_app.yaml" >/dev/null || { say "$APP_YAML 을 컨테이너에 못 넣음"; exit 2; }
    in_apps "source /opt/ros/jazzy/setup.bash; [ -f \$HOME/limo_jazzy_ws/deps_env.sh ] && source \$HOME/limo_jazzy_ws/deps_env.sh
      setsid nohup env --default-signal=INT ros2 run rosbridge_server rosbridge_websocket --ros-args -r __node:=rosbridge_app --params-file /tmp/rosbridge_app.yaml -p port:=$APP_PORT > /tmp/ts_app_bridge.log 2>&1 < /dev/null & echo \$! > /tmp/ts_app_bridge.pid
      for i in \$(seq 30); do grep -q 'started on port' /tmp/ts_app_bridge.log && break; sleep 0.5; done; tail -n 3 /tmp/ts_app_bridge.log"
    app_bridge_ok && say "앱 rosbridge $APP_PORT 켜짐" || { say "앱 rosbridge $APP_PORT 응답 없음 -> app-bridge-log"; exit 2; } ;;
  app-bridge-down)
    # setsid 로 켰으므로 프로세스 묶음(ros2 launch + rosbridge)을 한 번에 끈다. rosbridge 는 끝나는 데 몇 초 걸림
    in_apps 'p=$(cat /tmp/ts_app_bridge.pid 2>/dev/null); [ -z "$p" ] && { echo 꺼져 있음; exit 0; }
      kill -TERM -- -$p 2>/dev/null; for i in $(seq 20); do kill -0 -- -$p 2>/dev/null || { rm -f /tmp/ts_app_bridge.pid; echo 꺼짐; exit 0; }; sleep 0.5; done
      kill -KILL -- -$p 2>/dev/null; rm -f /tmp/ts_app_bridge.pid; echo SIGKILL' ;;
  app-bridge-log)
    in_apps "tail -n ${2:-40} /tmp/ts_app_bridge.log" ;;
  loc-up)
    # 위치 추정 노드 + Nav2 다리 (늘 켬). 코드 = ~/ts_demo/nav2 (deploy_demo.sh), 설정 = ~/ts_demo/config/demo_runner.yaml
    for nm in ts_localizer ts_nav_bridge; do
      in_apps "p=\$(cat /tmp/$nm.pid 2>/dev/null); [ -n \"\$p\" ] && kill -0 \$p 2>/dev/null && { echo '$nm 이미 켜져 있음'; exit 0; }
        $LOGROT; rot /tmp/$nm.log; source /opt/ros/jazzy/setup.bash; export TS_NAV_DIR=$TS_DEMO_DIR/nav
        setsid nohup env --default-signal=INT python3 -u $TS_DEMO_DIR/nav2/$nm.py --config $TS_DEMO_DIR/config/demo_runner.yaml > /tmp/$nm.log 2>&1 < /dev/null & echo \$! > /tmp/$nm.pid
        sleep 3; kill -0 \$(cat /tmp/$nm.pid) 2>/dev/null && echo '$nm 켜짐' || { echo '$nm 안 켜짐:'; tail -n 15 /tmp/$nm.log; exit 2; }" || exit 2
    done ;;
  loc-down)
    for nm in ts_nav_bridge ts_localizer; do
      in_apps "p=\$(cat /tmp/$nm.pid 2>/dev/null); [ -z \"\$p\" ] && { echo '$nm 꺼져 있음'; exit 0; }
        kill -INT -- -\$p 2>/dev/null; for i in \$(seq 20); do kill -0 -- -\$p 2>/dev/null || { rm -f /tmp/$nm.pid; echo '$nm 꺼짐'; exit 0; }; sleep 0.25; done
        kill -TERM -- -\$p 2>/dev/null; rm -f /tmp/$nm.pid; echo '$nm SIGTERM'"
    done ;;
  loc-log)
    in_apps "tail -n ${2:-30} /tmp/ts_localizer.log; echo ----; tail -n ${2:-30} /tmp/ts_nav_bridge.log" ;;
  nav2-up)
    # Nav2 (표준 입구 /goal_pose·navigate_to_pose·navigate_through_poses·follow_waypoints). 위치 추정 노드가 먼저 켜져 있어야 활성화가 바로 끝남
    in_apps "p=\$(cat /tmp/ts_nav2.pid 2>/dev/null); [ -n \"\$p\" ] && kill -0 \$p 2>/dev/null" && { say "Nav2 이미 켜져 있음"; exit 0; }
    in_apps "$LOGROT; rot /tmp/ts_nav2.log; source /opt/ros/jazzy/setup.bash
      setsid nohup env --default-signal=INT ros2 launch $TS_DEMO_DIR/nav2/nav2_demo.launch.py $([ "$NAV2_DOCKING" = 1 ] && echo with_docking:=true) > /tmp/ts_nav2.log 2>&1 < /dev/null & echo \$! > /tmp/ts_nav2.pid
      for i in \$(seq 60); do grep -q 'Managed nodes are active' /tmp/ts_nav2.log && break; sleep 1; done
      grep -q 'Managed nodes are active' /tmp/ts_nav2.log && echo 'Nav2 활성화 끝' || { echo 'Nav2 가 60 s 안에 활성화 안 됨 (nav2-log)'; exit 2; }" ;;
  nav2-down)
    in_apps 'p=$(cat /tmp/ts_nav2.pid 2>/dev/null); [ -z "$p" ] && { echo "Nav2 꺼져 있음"; exit 0; }
      kill -INT -- -$p 2>/dev/null; for i in $(seq 30); do kill -0 -- -$p 2>/dev/null || { rm -f /tmp/ts_nav2.pid; echo "Nav2 꺼짐"; exit 0; }; sleep 0.5; done
      kill -TERM -- -$p 2>/dev/null; sleep 3; kill -0 -- -$p 2>/dev/null && kill -KILL -- -$p 2>/dev/null; rm -f /tmp/ts_nav2.pid; echo "Nav2 SIGTERM/SIGKILL"' ;;
  nav2-log)
    in_apps "tail -n ${2:-40} /tmp/ts_nav2.log" ;;
  bt-up)
    # 자리 세팅 BT (~/ts_demo/bt/run_bt_limo.sh): 태블릿 /ts/order 를 받아 LIMO 혼자 끝까지 (11/25 리드). Nav2 (도킹) 가 먼저 켜져 있어야 함.
    # 팔은 진짜 서버를 쓴다. 흉내 팔 서버는 기본으로 안 켠다 (11/26: 예전 MOCK_ARM 기본값 1 로 실물에서 흉내 서버가 같이 켜졌음).
    # 팔 없이 주행만 시험할 때만 MOCK=1 bash limo_jazzy.sh bt-up (run_bt_limo.sh 가 크게 경고를 찍는다)
    # 진짜 팔 다리 (ts_arm_bt_bridge.py) 는 MOCK 이 아니면 run_bt_limo.sh 가 같이 켠다 (로그 /tmp/ts_arm_bridge.log).
    #   ARM_OFF=1 bash limo_jazzy.sh bt-up   팔 끔: 팔에 아무것도 안 보내고 주행만 (흉내 서버 없이)
    #   SKIP_PICK=1 bash limo_jazzy.sh bt-up 집기·놓기 건너뜀: scan 은 진짜 팔로, 식탁·홈까지 주행
    #   PLACE_MODE=park_only bash limo_jazzy.sh bt-up  진짜 팔로 집고 자리 옆 주차까지만 (그리퍼 안 엶, 주문당 1개)
    #   TS_ITEMS=cup bash limo_jazzy.sh bt-up 물건 고르기 (기본 plate,cup,spoon,chopsticks = 1인 4개, 왕복 4번). TS_REPLAN=0 = 리플랜 끔
    in_apps "p=\$(cat /tmp/ts_bt.pid 2>/dev/null); [ -n \"\$p\" ] && kill -0 \$p 2>/dev/null" && { say "BT 이미 켜져 있음"; exit 0; }
    in_apps "$BT_REAP"   # 손으로 띄웠거나 안 죽은 옛 BT 가 남아 있으면 먼저 정리 (BT 는 반드시 하나만)
    in_apps "$LOGROT; rot /tmp/ts_bt.log /tmp/ts_arm_bridge.log; MOCK=${MOCK:-0} ARM_OFF=${ARM_OFF:-0} SKIP_PICK=${SKIP_PICK:-0} ${TS_ITEMS:+TS_ITEMS=$TS_ITEMS} ${TS_REPLAN:+TS_REPLAN=$TS_REPLAN} ${PLACE_MODE:+PLACE_MODE=$PLACE_MODE} setsid nohup env --default-signal=INT bash $TS_DEMO_DIR/bt/${TS_BT_SCRIPT:-run_bt_plate_flow.sh} > /tmp/ts_bt.log 2>&1 < /dev/null & echo \$! > /tmp/ts_bt.pid
      for i in \$(seq 30); do grep -qE '주문|Traceback|Error' /tmp/ts_bt.log && break; sleep 1; done; grep -m1 '=== BT 팔 모드' /tmp/ts_bt.log; tail -n 5 /tmp/ts_bt.log" ;;
  bt-down)
    in_apps "$BT_REAP"; say "BT 꺼짐" ;;
  bt-log)
    in_apps "tail -n ${2:-40} /tmp/ts_bt.log; echo '--- 팔 다리 (/tmp/ts_arm_bridge.log) ---'; tail -n 10 /tmp/ts_arm_bridge.log 2>/dev/null" ;;
  demo)
    shift
    D=$HOME/ts_demo
    [ "${LOCAL:-0}" = 1 ] && D=${TS_DEMO_DIR:-$D}
    if grep -q '/opt/ros/humble' "$D/scripts/demo.sh" 2>/dev/null; then
      say "$D/scripts/demo.sh 가 아직 Humble 을 부른다 -> limo_jazzy/apps/patches/ts_demo_jazzy.patch 가 들어간 판으로 배포 (문서 9-3)"; exit 2
    fi
    in_apps "TS_NAV_DIR=$D/nav bash $D/scripts/demo.sh $*" ;;
  move)
    shift
    in_apps "source /opt/ros/jazzy/setup.bash && python3 -u \$TS_APPS_DIR/safe_move.py $*" ;;

  # ---------------------------------------------------------------- 부팅·부하
  boot)
    # limo_boot.sh (팔) 가 끝난 뒤 부른다: 팔 -> 센서 -> 위치 추정 -> (BOOT_NAV2=1 이면 Nav2) -> 음성 -> 앱 rosbridge.
    # 실행기(바퀴를 스스로 움직이는 것)는 자동으로 켜지 않는다. 앱·RViz 목표는 실행기 /ts/nav/goal (demo.sh serve·goto) 이 받는다.
    # Nav2 는 기본으로 안 켠다 (11/22·11/23 리드: 이동은 모두 실행기 길 찾기 = 지역 지도 + A*. 켜 두면 /goal_pose 로 Nav2 가 따로 바퀴를 움직일 수 있음)
    [ -f "$HOME/ts_noauto" ] && { say "~/ts_noauto 가 있어 켜지 않음"; exit 0; }
    for _ in $(seq 30); do docker info >/dev/null 2>&1 && break; sleep 2; done
    sleep "${BOOT_SETTLE_S:-20}"     # 호스트 자동 시작(teleop 등)이 있으면 그것이 먼저 뜰 시간을 준 뒤 본다
    # 컨테이너 /tmp 는 재부팅해도 남는다 -> 예전 pid 파일을 지워야 'X 이미 켜져 있음' 으로 속지 않는다 (11/25)
    docker start "$APPS" >/dev/null 2>&1 && in_apps 'rm -f /tmp/ts_*.pid' 2>/dev/null
    pids=$(host_pids)
    if [ -n "$pids" ]; then say "호스트 센서 프로세스가 장치를 잡고 있음 ($pids) -> 컨테이너를 켜지 않음 (호스트 자동 시작을 먼저 끈다, 문서 9-6)"; exit 3; fi
    docker inspect "$NAME" >/dev/null 2>&1 || bash "$SELF" create || exit 2
    # shellcheck disable=SC2086
    bash "$SELF" up $BOOT_UP_ARGS || exit 2
    docker inspect "$APPS" >/dev/null 2>&1 || bash "$SELF" apps-create || exit 2
    docker start "$APPS" >/dev/null || exit 2
    nav_ok=1
    if [ -f "$TS_DEMO_DIR/nav2/ts_localizer.py" ]; then
      bash "$SELF" loc-up || { nav_ok=0; say "위치 추정을 못 켬 -> Nav2 도 안 켬 (loc-log)"; }
      [ $nav_ok = 1 ] && [ "$BOOT_NAV2" = 1 ] && { bash "$SELF" nav2-up || { nav_ok=0; say "Nav2 를 못 켬 (nav2-log). 센서·음성·앱은 그대로"; }; }
      [ $nav_ok = 1 ] && [ "$BOOT_NAV2" != 1 ] && nav_ok=2
      [ $nav_ok = 1 ] && [ "$BOOT_BT" = 1 ] && [ -f "$TS_DEMO_DIR/bt/run_bt_limo.sh" ] && { bash "$SELF" bt-up || say "BT 를 못 켬 (bt-log)"; }
    else nav_ok=0; say "$TS_DEMO_DIR/nav2/ts_localizer.py 없음 (deploy_demo.sh 먼저) -> 위치 추정·Nav2 안 켬"; fi
    bash "$SELF" voice-up
    bash "$SELF" app-bridge-up || say "앱 rosbridge 를 못 켬 (센서·음성은 그대로). app-bridge-log 확인"
    say "boot 끝 (센서 + $([ $nav_ok = 1 ] && echo '위치 추정 + Nav2 + ')$([ $nav_ok = 2 ] && echo '위치 추정 + ')음성 + 앱 rosbridge $APP_PORT). 실행기는 사람이 demo.sh 로 켠다" ;;
  load)
    s=${2:-10}
    say "부하 ${s} s (팔 YOLO + Orbbec + 컨테이너들이 다 켜진 상태에서 잰다)"
    docker stats --no-stream --format 'table {{.Name}}\t{{.CPUPerc}}\t{{.MemUsage}}\t{{.NetIO}}'
    free -m | head -2
    if command -v tegrastats >/dev/null; then timeout "$s" tegrastats --interval 1000 | tail -n 3; else top -b -n 2 -d "$s" | grep -E '^(%Cpu|MiB)' | tail -n 3; fi
    top -b -n 1 -o %CPU | sed -n 7,17p ;;
  *) sed -n 2,40p "$0"; exit 1 ;;
esac
