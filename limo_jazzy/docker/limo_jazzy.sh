#!/bin/bash
# LIMO 호스트에서 Jazzy 컨테이너 두 개를 만들고 켜고 끈다. 호스트에는 아무것도 설치·수정하지 않는다.
#   limo_jazzy : 바퀴·라이다·카메라·EKF·rosbridge 9091 (limo_jazzy_bringup)
#   ts_apps    : 우리 프로그램 — 자율 실행기 ts_demo, 안전 이동 safe_move, 음성 ts_voice (같은 이미지, 코드는 호스트 폴더 연결)
# 팔 컨테이너(open_manipulator, physical_ai_server)는 건드리지 않는다 (limo_boot.sh 가 켬). 9092 도 그쪽 것.
#
# 센서:   host-status | host-stop | create | up [launch 인자...] | down | status | log [줄] | check [초] [--arm] | remove
# 프로그램: apps-create | apps-remove | apps-status
#         voice-up | voice-down | voice-log [줄]
#         app-bridge-up | app-bridge-down | app-bridge-log [줄]   휴대폰 리모컨 앱 전용 rosbridge 9093 (허용 목록만, apps/rosbridge_app.launch.py)
#         demo <demo.sh 인자...>     예: demo check / demo dry --items plate / demo live --steps holder / demo stop / demo log
#         move turn <도> | move drive <m> [속도] [self_r]     (safe_move, 닫힌 고리 + 장애물 정지)
# 점검:   host-ros      호스트에 남은 ROS 프로그램 (0 개여야 끝 상태)
#         ros-env       지금 통신 설정과 팔 드라이버 설정 비교
#         load [초]     CPU·메모리 (docker stats, tegrastats, free)
#         boot          부팅 자동 시작용 (limo_boot.sh 끝에서 부름): 호스트 센서가 장치를 안 잡았을 때만 센서 -> 음성 -> 앱 rosbridge 순서로 켬
#
# 설정 파일 (있으면 읽음): ~/limo_jazzy/limo_jazzy.env   예)
#   LIMO_BASE_DEV=/dev/ttyTHS1
#   LIMO_LIDAR_DEV=/dev/serial/by-id/usb-Silicon_Labs_CP2102_..._0001-if00-port0     # 번호(/dev/ttyUSB0) 대신 by-id (호스트 실측 11/19)
#   (바퀴: 호스트 udev 이름 /dev/ttylimo -> ttyTHS1 과 같은 장치. 기본값 그대로 두면 됨)
# 환경 변수:
#   LIMO_BASE_DEV   바퀴 직렬 장치 (기본 /dev/ttyTHS1 = 호스트 udev ttylimo 의 실제 장치, 460800 은 소스 고정)
#   LIMO_LIDAR_DEV  라이다 장치 (기본 /dev/ydlidar). /dev/ttyUSB* 번호는 거부 -> /dev/serial/by-id/...
#   DEV_MODE        devices(기본) | privileged(모든 /dev, 카메라가 안 잡힐 때만)
#   ROS_DOMAIN_ID   기본 0 (팔 드라이버와 같게, 11/18 실물)    RMW_IMPLEMENTATION 기본 rmw_fastrtps_cpp
#   ROS_AUTOMATIC_DISCOVERY_RANGE 기본 LOCALHOST (우리 컨테이너는 이 컴퓨터 안의 노드만 찾음 -> 와이파이·Tailscale 의 다른 ROS 와 안 섞임)
#   FASTDDS_BUILTIN_TRANSPORTS 기본 UDPv4 (컨테이너끼리 공유 메모리로는 안 넘어가는 문제, 11/02·11/17)
#   TS_VOICE_SRC (기본 ~/table_setting_ws/src/ts_voice)  TS_VOICE_DIR (기본 ~/.local/share/ts_voice)
#   TS_VOICE_CARDS (기본 'GeneralPlus,USB PnP Audio Device')
#   APP_PORT (기본 9093) 앱 전용 rosbridge 포트. 9091 = 센서 컨테이너(모든 토픽, 개발용), 9092 = 팔
#   IMAGE (기본 limo-jazzy:0.2)  NAME (기본 limo_jazzy)  APPS (기본 ts_apps)
#   LOCAL=1  docker 없이 이 컴퓨터에서 바로 실행 (데스크탑 시험용: demo·move·voice-up)
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
ENVF=${LIMO_JAZZY_ENV:-$HERE/../limo_jazzy.env}
# shellcheck disable=SC1090
[ -f "$ENVF" ] && . "$ENVF"
IMAGE=${IMAGE:-limo-jazzy:0.2}
NAME=${NAME:-limo_jazzy}
APPS=${APPS:-ts_apps}
LIMO_BASE_DEV=${LIMO_BASE_DEV:-/dev/ttyTHS1}
LIMO_LIDAR_DEV=${LIMO_LIDAR_DEV:-/dev/ydlidar}
DEV_MODE=${DEV_MODE:-devices}
DOMAIN=${ROS_DOMAIN_ID:-0}
RMW=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}
FDDS=${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}
TS_VOICE_SRC=${TS_VOICE_SRC:-$HOME/table_setting_ws/src/ts_voice}
TS_VOICE_DIR=${TS_VOICE_DIR:-$HOME/.local/share/ts_voice}
TS_VOICE_CARDS=${TS_VOICE_CARDS:-GeneralPlus,USB PnP Audio Device}
APP_PORT=${APP_PORT:-9093}
SRC='source /opt/ros/jazzy/setup.bash && source /root/limo_jazzy_ws/install/setup.bash'
ASRC='source /opt/ros/jazzy/setup.bash'
say() { echo "$(date '+%T') $*"; }
# 모든 docker exec 에 같은 통신 설정을 넣는다 (컨테이너를 만들 때 값과 달라도 이 값이 이김)
ROSENV=(-e ROS_DOMAIN_ID="$DOMAIN" -e RMW_IMPLEMENTATION="$RMW" -e ROS_AUTOMATIC_DISCOVERY_RANGE="$RANGE"
        -e FASTDDS_BUILTIN_TRANSPORTS="$FDDS")

# ts_apps 안에서 명령 (LOCAL=1 이면 이 컴퓨터에서 같은 환경으로)
in_apps() {
  if [ "${LOCAL:-0}" = 1 ]; then
    env ROS_DOMAIN_ID="$DOMAIN" RMW_IMPLEMENTATION="$RMW" ROS_AUTOMATIC_DISCOVERY_RANGE="$RANGE" \
        FASTDDS_BUILTIN_TRANSPORTS="$FDDS" TS_APPS_DIR="$HERE/../apps" PYTHONPATH="$TS_VOICE_SRC:${PYTHONPATH:-}" bash -c "unset ROS_LOCALHOST_ONLY; $1"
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
app_bridge_ok() {
  exec 3<>"/dev/tcp/127.0.0.1/$APP_PORT" 2>/dev/null || return 1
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
    lp=$(for p in $(host_pids); do tr '\0' ' ' < /proc/$p/cmdline | grep -q 'teleop_launch.py' && echo $p; done | head -1)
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
    echo "우리 컨테이너: ROS_DOMAIN_ID=$DOMAIN RMW=$RMW ROS_AUTOMATIC_DISCOVERY_RANGE=$RANGE FASTDDS_BUILTIN_TRANSPORTS=$FDDS"
    echo -n "팔 드라이버(open_manipulator ros2_control_node): "
    docker exec open_manipulator bash -c 'p=$(pgrep -f ros2_control_node | head -1); [ -n "$p" ] && tr "\0" "\n" < /proc/$p/environ | grep -E "^(ROS_DOMAIN_ID|RMW_IMPLEMENTATION|ROS_AUTOMATIC_DISCOVERY_RANGE|ROS_LOCALHOST_ONLY|FASTDDS_BUILTIN_TRANSPORTS)=" | tr "\n" " " || echo "안 켜짐"' 2>/dev/null || echo "(컨테이너 없음)"
    echo
    echo "-> 도메인·RMW 가 같아야 서로 보인다. 팔이 SUBNET(기본)이고 우리가 LOCALHOST 여도 같은 컴퓨터 안에서는 통한다 (데스크탑 시험, 문서 9절)." ;;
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
    [ "${IPC_HOST:-0}" = 1 ] && devs+=(--ipc host)
    docker run -d --name "$NAME" --restart no --network host "${ROSENV[@]}" \
      -e LIMO_BASE_PORT="${LIMO_BASE_DEV#/dev/}" -v /etc/localtime:/etc/localtime:ro \
      "${devs[@]}" "$IMAGE" sleep infinity && say "$NAME 만듦 ($DEV_MODE, domain $DOMAIN, $RANGE, $RMW, $FDDS)" ;;
  up)
    shift
    docker start "$NAME" >/dev/null || exit 2
    pids=$(host_pids); [ -n "$pids" ] && { say "호스트 센서 프로세스가 아직 있음: $pids -> host-stop 먼저"; exit 3; }
    if docker exec "$NAME" bash -c '[ -s /tmp/bringup.pid ] && kill -0 $(cat /tmp/bringup.pid) 2>/dev/null'; then say "이미 켜져 있음"; exit 0; fi
    if ! echo " $* " | grep -q ' rosbridge:=false ' && port_busy "${RB_PORT:-9091}"; then
      say "포트 ${RB_PORT:-9091} 를 이미 누가 씀 (호스트 rosbridge?) -> 그것을 PID 로 끄거나 rosbridge:=false"; ss -ltnp 2>/dev/null | grep ":${RB_PORT:-9091} "; exit 3
    fi
    docker exec "${ROSENV[@]}" "$NAME" bash -c "$SRC && setsid nohup ros2 launch limo_jazzy_bringup limo_jazzy_bringup.launch.py base_port:=\$LIMO_BASE_PORT $* > /tmp/bringup.log 2>&1 < /dev/null & echo \$! > /tmp/bringup.pid"
    sleep 8; "$0" status ;;
  down)
    docker exec "$NAME" bash -c 'p=$(cat /tmp/bringup.pid 2>/dev/null); [ -n "$p" ] && kill -INT $p 2>/dev/null; for i in $(seq 15); do kill -0 $p 2>/dev/null || exit 0; sleep 1; done; kill -TERM $p; exit 1' \
      && say "꺼짐" || say "15 s 안에 안 꺼져 SIGTERM 보냄" ;;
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
    "$0" down >/dev/null 2>&1; docker rm -f "$NAME" && say "$NAME 지움 (이미지 $IMAGE 는 남김)" ;;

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
    # 호스트 사용자 번호로 돈다 -> 로그·자리 기록 파일 주인이 wego (root 파일이 안 생김). 경로도 호스트와 같게 ($HOME/...)
    docker run -d --name "$APPS" --restart no --network host "${ROSENV[@]}" \
      --user "$(id -u):$(id -g)" -e HOME="$HOME" -e ROS_LOG_DIR=/tmp/ros_log -e TS_NAV_DIR="$HOME/ts_demo/nav" \
      -e PYTHONPATH=/opt/ts_voice_src/ts_voice_pkg -v /etc/localtime:/etc/localtime:ro \
      "${mnt[@]}" "${snd[@]}" "$IMAGE" sleep infinity && say "$APPS 만듦 (uid $(id -u), domain $DOMAIN, $RANGE)" ;;
  apps-remove)
    "$0" app-bridge-down >/dev/null 2>&1; "$0" voice-down >/dev/null 2>&1; "$0" demo stop >/dev/null 2>&1; docker rm -f "$APPS" && say "$APPS 지움" ;;
  apps-status)
    docker ps -a --filter "name=^${APPS}$" --format '{{.Names}} {{.Status}}'
    in_apps 'for f in /tmp/ts_voice.pid /tmp/ts_demo_runner.pid; do p=$(cat $f 2>/dev/null); kill -0 $p 2>/dev/null && echo "$f PID $p 살아 있음" || echo "$f 꺼짐"; done; cat /proc/asound/cards 2>&1 | grep -E "^ ?[0-9]" ; id' ;;
  voice-up)
    # ts_voice 는 빌드 없이 소스 폴더를 PYTHONPATH 로 쓴다 (ament_python, 진입점 say_node:main). 호스트 install/ (Humble) 은 안 씀
    in_apps "[ -s /tmp/ts_voice.pid ] && kill -0 \$(cat /tmp/ts_voice.pid) 2>/dev/null && { echo '이미 켜져 있음'; exit 0; }
      source /opt/ros/jazzy/setup.bash
      setsid nohup python3 -u -c 'from ts_voice.say_node import main; main()' --ros-args \
        -p voice_dir:=$(printf %q "$TS_VOICE_DIR") -p alsa_card_name:=$(printf %q "$TS_VOICE_CARDS") ${TS_VOICE_ARGS:-} > /tmp/ts_voice.log 2>&1 < /dev/null & echo \$! > /tmp/ts_voice.pid
      sleep 3; tail -n 5 /tmp/ts_voice.log" ;;
  voice-down)
    in_apps 'p=$(cat /tmp/ts_voice.pid 2>/dev/null); [ -n "$p" ] && kill -INT $p 2>/dev/null; for i in $(seq 5); do kill -0 $p 2>/dev/null || { echo 꺼짐; exit 0; }; sleep 1; done; kill -TERM $p; echo "SIGTERM"' ;;
  voice-log)
    in_apps "tail -n ${2:-40} /tmp/ts_voice.log" ;;
  app-bridge-up)
    # 휴대폰 리모컨 앱 전용 rosbridge. 허용 목록(보내기 /ts/order·/ts/demo/stop, 받기 상태·말·지도·자세·라이다) 밖은 모두 막힘
    in_apps "p=\$(cat /tmp/ts_app_bridge.pid 2>/dev/null); [ -n \"\$p\" ] && kill -0 \$p 2>/dev/null" && { say "이미 켜져 있음 (포트 $APP_PORT)"; exit 0; }
    port_busy "$APP_PORT" && { say "포트 $APP_PORT 를 이미 누가 씀 -> 확인 뒤 PID 로 끈다"; ss -ltnp 2>/dev/null | grep ":$APP_PORT "; exit 3; }
    in_apps "source /opt/ros/jazzy/setup.bash; [ -f \$HOME/limo_jazzy_ws/deps_env.sh ] && source \$HOME/limo_jazzy_ws/deps_env.sh
      setsid nohup ros2 launch \$TS_APPS_DIR/rosbridge_app.launch.py port:=$APP_PORT > /tmp/ts_app_bridge.log 2>&1 < /dev/null & echo \$! > /tmp/ts_app_bridge.pid
      for i in \$(seq 30); do grep -q 'started on port' /tmp/ts_app_bridge.log && break; sleep 0.5; done; tail -n 3 /tmp/ts_app_bridge.log"
    app_bridge_ok && say "앱 rosbridge $APP_PORT 켜짐" || { say "앱 rosbridge $APP_PORT 응답 없음 -> app-bridge-log"; exit 2; } ;;
  app-bridge-down)
    # setsid 로 켰으므로 프로세스 묶음(ros2 launch + rosbridge)을 한 번에 끈다. rosbridge 는 끝나는 데 몇 초 걸림
    in_apps 'p=$(cat /tmp/ts_app_bridge.pid 2>/dev/null); [ -z "$p" ] && { echo 꺼져 있음; exit 0; }
      kill -TERM -- -$p 2>/dev/null; for i in $(seq 20); do kill -0 -- -$p 2>/dev/null || { rm -f /tmp/ts_app_bridge.pid; echo 꺼짐; exit 0; }; sleep 0.5; done
      kill -KILL -- -$p 2>/dev/null; rm -f /tmp/ts_app_bridge.pid; echo SIGKILL' ;;
  app-bridge-log)
    in_apps "tail -n ${2:-40} /tmp/ts_app_bridge.log" ;;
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
    # limo_boot.sh (팔) 가 끝난 뒤 부른다: 팔 -> 센서 -> 음성. 실행기(바퀴를 움직이는 것)는 자동으로 켜지 않는다.
    [ -f "$HOME/ts_noauto" ] && { say "~/ts_noauto 가 있어 켜지 않음"; exit 0; }
    for _ in $(seq 30); do docker info >/dev/null 2>&1 && break; sleep 2; done
    sleep "${BOOT_SETTLE_S:-20}"     # 호스트 자동 시작(teleop 등)이 있으면 그것이 먼저 뜰 시간을 준 뒤 본다
    pids=$(host_pids)
    if [ -n "$pids" ]; then say "호스트 센서 프로세스가 장치를 잡고 있음 ($pids) -> 컨테이너를 켜지 않음 (호스트 자동 시작을 먼저 끈다, 문서 9-6)"; exit 3; fi
    docker inspect "$NAME" >/dev/null 2>&1 || "$0" create || exit 2
    "$0" up || exit 2
    docker inspect "$APPS" >/dev/null 2>&1 || "$0" apps-create || exit 2
    docker start "$APPS" >/dev/null && "$0" voice-up
    "$0" app-bridge-up || say "앱 rosbridge 를 못 켬 (센서·음성은 그대로). app-bridge-log 확인"
    say "boot 끝 (센서 + 음성 + 앱 rosbridge $APP_PORT). 실행기는 사람이 demo.sh 로 켠다" ;;
  load)
    s=${2:-10}
    say "부하 ${s} s (팔 YOLO + Orbbec + 컨테이너들이 다 켜진 상태에서 잰다)"
    docker stats --no-stream --format 'table {{.Name}}\t{{.CPUPerc}}\t{{.MemUsage}}\t{{.NetIO}}'
    free -m | head -2
    if command -v tegrastats >/dev/null; then timeout "$s" tegrastats --interval 1000 | tail -n 3; else top -b -n 2 -d "$s" | grep -E '^(%Cpu|MiB)' | tail -n 3; fi
    top -b -n 1 -o %CPU | sed -n 7,17p ;;
  *) sed -n 2,32p "$0"; exit 1 ;;
esac
