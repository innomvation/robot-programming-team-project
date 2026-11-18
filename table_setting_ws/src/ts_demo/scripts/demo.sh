#!/bin/bash
# LIMO 에서 demo_runner 켜고 끄기 (호스트 셸, Humble). 위치: ~/ts_demo/scripts/demo.sh
#   demo.sh check                 토픽·자리 기록·지금 보이는 다리·식탁 옆면 직선과 1명 자리 배치 계획 (읽기만)
#   demo.sh detect [--n 10]       지금 라이다로 식기함·식탁을 크기(직사각형 윤곽)로 판별, 등록되면 주차 자리 계산 (읽기만, 파일 안 씀)
#   demo.sh pose NAME             지금 자세를 자리 NAME 으로 기록 (읽기만)       예: home, holder_plate, table1_seat1, via_table
#   demo.sh teach NAME            (선택, 예전 방식) 지금 보이는 다리를 라이다 자리 NAME 으로 기록. 크기로 찾기(geom.enabled)면 안 써도 됨
#   demo.sh legs                  지금 라이다 다리 후보 (읽기만)
#   demo.sh dry  [--items ...]    DRY: 계획만 로그 (바퀴·팔·음성 안 보냄), 앞에서 돈다. 예: --items plate,cup
#   demo.sh live [--steps ...]    실제 실행 (뒤에서 돈다). 예: demo.sh live --steps holder   (식기함 주차만)
#   demo.sh stop                  /ts/demo/stop + Ctrl-C 신호 -> 바퀴 0, 팔 stop
#   demo.sh log                   마지막 실행 출력 따라 보기
set +u
D=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/humble/setup.bash
set -u
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4      # 컨테이너(Jazzy) 의 /ts/arm/status 가 공유 메모리로는 안 옴 (11/18 확인)
export TS_NAV_DIR=$D/nav
PY="python3 -u $D/scripts/demo_runner.py --config $D/config/demo_runner.yaml"
PID=/tmp/ts_demo_runner.pid
OUT=$D/logs/latest.out
mkdir -p $D/logs
cmd=${1:-}; shift || true
case "$cmd" in
  check) exec $PY check ;;
  detect) exec $PY detect "$@" ;;
  pose)  exec $PY pose "$@" ;;
  teach) ROS_LOCALHOST_ONLY=1 exec python3 $D/nav/lidar_align.py --config $D/nav/lidar_align.yaml teach "$@" ;;
  legs)  ROS_LOCALHOST_ONLY=1 exec python3 $D/nav/lidar_align.py --config $D/nav/lidar_align.yaml legs ;;
  dry)   exec $PY run "$@" ;;
  live)
    if [ -f $PID ] && kill -0 "$(cat $PID)" 2>/dev/null; then echo "이미 실행 중 (pid $(cat $PID))"; exit 1; fi
    setsid nohup $PY run --live "$@" > $OUT 2>&1 &
    echo $! > $PID; echo "시작 pid $! (로그 $OUT, 멈춤: $0 stop)" ;;
  stop)
    ROS_LOCALHOST_ONLY=1 timeout 5 ros2 topic pub --once /ts/demo/stop std_msgs/msg/Empty '{}' >/dev/null 2>&1 &
    if [ -f $PID ]; then kill -INT "$(cat $PID)" 2>/dev/null; sleep 2; kill -0 "$(cat $PID)" 2>/dev/null && kill -TERM "$(cat $PID)"; rm -f $PID; fi
    ROS_LOCALHOST_ONLY=1 timeout 5 ros2 topic pub --times 5 -r 10 /cmd_vel geometry_msgs/msg/Twist '{}' >/dev/null 2>&1
    echo "멈춤 보냄" ;;
  log) exec tail -n 50 -f $OUT ;;
  *) sed -n 2,13p "$0"; exit 1 ;;
esac
