#!/bin/bash
# 컨테이너(open_manipulator) 안에서 팔 명령 데몬 켜기 / 끄기. 개발용 - 시연 전에는 stop. 설명: docs/setup/arm_daemon.md
# usage: arm_daemon.sh start | stop | restart | status | log [줄 수]
#   start: 팔 드라이버(ros2_control_node) 프로세스의 RMW_IMPLEMENTATION·ROS_DOMAIN_ID·ZENOH_* 등을 그대로 복사해 켠다
#          (이미 export 한 값이 있으면 그 값). 기본은 follower_ai: ROBOT_MODE=real RIO_ARM_TOPIC=/leader/joint_trajectory
#          RIO_GRIPPER=arm_joint. omx_f.launch.py 로 켰으면 ARM_LAUNCH=omx_f (robot_io.yaml real 기본값 = action 그리퍼).
#          DRY_RUN=1 이면 아무것도 보내지 않는 데몬.
#   stop : PID 파일의 프로세스만 끈다 (이름으로 죽이지 않음). 동작 중이면 데몬이 지금 자세 유지 궤적을 보내고 끝난다.
HERE=$(cd "$(dirname "$0")/.." && pwd)
PIDF=${ARMD_PIDFILE:-/tmp/arm_daemon.pid}
LOGF=${ARMD_LOG:-/tmp/arm_daemon.log}
running() { [ -f "$PIDF" ] && kill -0 "$(cat "$PIDF")" 2>/dev/null; }

do_stop() {
  if ! running; then echo "안 켜져 있음"; rm -f "$PIDF"; return 0; fi
  pid=$(cat "$PIDF"); kill "$pid"
  for _ in $(seq 30); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done
  kill -0 "$pid" 2>/dev/null && { echo "3 s 안에 안 꺼짐 → SIGKILL $pid"; kill -9 "$pid"; }
  rm -f "$PIDF"; echo "끔 (PID $pid)"
}

do_start() {
  if running; then echo "이미 켜져 있음 PID $(cat "$PIDF")"; return 0; fi
  set +u
  source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
  drv=$(pgrep -f ros2_control_node | head -1)
  if [ -n "$drv" ]; then
    while IFS= read -r kv; do
      k=${kv%%=*}
      [ -z "${!k}" ] && export "$kv"
    done < <(tr '\0' '\n' < "/proc/$drv/environ" | grep -E '^(RMW_IMPLEMENTATION|ROS_DOMAIN_ID|ROS_AUTOMATIC_DISCOVERY_RANGE|ROS_LOCALHOST_ONLY|ZENOH_[A-Z_]*|FASTRTPS_DEFAULT_PROFILES_FILE|CYCLONEDDS_URI)=')
    echo "팔 드라이버 PID $drv 의 RMW 설정을 씀"
  else
    echo "경고: ros2_control_node 프로세스가 없음 (팔 드라이버를 안 켰나?) - 지금 셸 값으로 켠다"
  fi
  export ROBOT_MODE=${ROBOT_MODE:-real}
  if [ "${ARM_LAUNCH:-follower_ai}" = follower_ai ]; then
    export RIO_ARM_TOPIC=${RIO_ARM_TOPIC:-/leader/joint_trajectory} RIO_GRIPPER=${RIO_GRIPPER:-arm_joint}
  fi
  echo "RMW=${RMW_IMPLEMENTATION:-(기본)} ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} ROBOT_MODE=$ROBOT_MODE" \
       "RIO_ARM_TOPIC=${RIO_ARM_TOPIC:-(yaml)} RIO_GRIPPER=${RIO_GRIPPER:-(yaml)} DRY_RUN=${DRY_RUN:-0}"
  cd "$HERE" || exit 1
  echo "===== $(date '+%F %T') start" >> "$LOGF"
  setsid nohup python3 -u scripts/arm_daemon.py < /dev/null >> "$LOGF" 2>&1 &
  echo $! > "$PIDF"
  sleep 2
  if running; then
    echo "켜짐 PID $(cat "$PIDF"), 로그 $LOGF"
    python3 scripts/arm_cli.py status
  else
    echo "켜지지 않음 - 로그:"; tail -20 "$LOGF"; rm -f "$PIDF"; return 1
  fi
}

case "${1:-status}" in
  start) do_start ;;
  stop) do_stop ;;
  restart) do_stop; do_start ;;
  status) if running; then python3 "$HERE/scripts/arm_cli.py" status; else echo "안 켜져 있음"; exit 1; fi ;;
  log) tail -n "${2:-40}" "$LOGF" ;;
  *) sed -n '2,9p' "$0"; exit 2 ;;
esac
