#!/bin/bash
# LIMO 에서 demo_runner 켜고 끄기 (ts_apps 컨테이너 안, Jazzy: limo_jazzy.sh demo ...). 위치: ~/ts_demo/scripts/demo.sh
#   demo.sh check                 토픽·자리 기록·지금 보이는 다리·식탁 옆면 직선과 1명 자리 배치 계획 (읽기만)
#   demo.sh detect [--n 10]       지금 라이다로 식기함·식탁을 크기(직사각형 윤곽)로 판별, 등록되면 주차 자리 계산 (읽기만, 파일 안 씀)
#   demo.sh map save|show         맵 만들기 (읽기만): 지금 보이는 식기함·식탁을 맵 파일로 (출발 자리 pose home 먼저), 맵 보기
#   demo.sh refl [--reset]        검은 스커트 반사 재기 (읽기만, 재질이 바뀌면): 가구 앞 자리를 바꿔 3~5 번 -> geom.table.refl 맞춘 값
#   demo.sh pose NAME             지금 자세를 자리 NAME 으로 기록 (읽기만)       예: home, holder, table1_seat1, via_table
#   demo.sh teach NAME            (선택, 예전 방식) 지금 보이는 다리를 라이다 자리 NAME 으로 기록. 크기로 찾기(geom.enabled)면 안 써도 됨
#   demo.sh legs                  지금 라이다 다리 후보 (읽기만)
#   demo.sh dry  [--items ...]    DRY: 계획만 로그 (바퀴·팔·음성 안 보냄), 앞에서 돈다. 예: --items plate,cup
#   demo.sh live [--steps ...]    실제 실행 (뒤에서 돈다). 예: demo.sh live --steps holder   (식기함 주차만)
#   demo.sh serve [--live]        리모컨 앱 주문(/ts/order "1번 테이블 1명")을 기다렸다가 실행, 상태는 /ts/demo/status (뒤에서 돈다)
#   demo.sh goto                  목표 대기: /ts/nav/goal (frame map|odom) 을 받으면 실행기 길 찾기 (지역 지도 + A*), 상태 /ts/nav/goal/status (serve 도 쉬는 중엔 받음)
#   demo.sh stop                  /ts/demo/stop + Ctrl-C 신호 -> 바퀴 0, 팔 stop
#   demo.sh log                   마지막 실행 출력 따라 보기
set +u
D=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
set -u
export FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}   # 컨테이너끼리 공유 메모리로는 안 옴 (11/18). 도메인·발견 범위는 limo_jazzy.sh 가 넣음
export TS_NAV_DIR=$D/nav
PY="python3 -u $D/scripts/demo_runner.py --config $D/config/demo_runner.yaml"
PID=/tmp/ts_demo_runner.pid
OUT=$D/logs/latest.out
mkdir -p $D/logs
cmd=${1:-}; shift || true
case "$cmd" in
  check) exec $PY check ;;
  detect) exec $PY detect "$@" ;;
  refl)  exec $PY refl "$@" ;;
  map)   exec $PY map "$@" ;;
  pose)  exec $PY pose "$@" ;;
  teach) exec python3 $D/nav/lidar_align.py --config $D/nav/lidar_align.yaml teach "$@" ;;
  legs)  exec python3 $D/nav/lidar_align.py --config $D/nav/lidar_align.yaml legs ;;
  dry)   exec $PY run "$@" ;;
  live)
    if [ -f $PID ] && kill -0 "$(cat $PID)" 2>/dev/null; then echo "이미 실행 중 (pid $(cat $PID))"; exit 1; fi
    setsid nohup $PY run --live "$@" > $OUT 2>&1 &
    echo $! > $PID; echo "시작 pid $! (로그 $OUT, 멈춤: $0 stop)" ;;
  goto)
    if [ -f $PID ] && kill -0 "$(cat $PID)" 2>/dev/null; then echo "이미 실행 중 (pid $(cat $PID))"; exit 1; fi
    setsid nohup $PY goto "$@" > $OUT 2>&1 &
    echo $! > $PID; echo "목표 대기 pid $! (/ts/nav/goal PoseStamped frame map|odom -> 실행기 길 찾기, 상태 /ts/nav/goal/status, 로그 $OUT, 멈춤: $0 stop)" ;;
  serve)
    if [ -f $PID ] && kill -0 "$(cat $PID)" 2>/dev/null; then echo "이미 실행 중 (pid $(cat $PID))"; exit 1; fi
    setsid nohup $PY serve "$@" > $OUT 2>&1 &
    echo $! > $PID; echo "주문 기다림 pid $! (로그 $OUT, 멈춤: $0 stop)" ;;
  stop)
    timeout 5 ros2 topic pub --once /ts/demo/stop std_msgs/msg/Empty '{}' >/dev/null 2>&1 &
    if [ -f $PID ]; then kill -INT "$(cat $PID)" 2>/dev/null; sleep 2; kill -0 "$(cat $PID)" 2>/dev/null && kill -TERM "$(cat $PID)"; rm -f $PID; fi
    timeout 5 ros2 topic pub --times 5 -r 10 /cmd_vel geometry_msgs/msg/Twist '{}' >/dev/null 2>&1
    echo "멈춤 보냄" ;;
  log) exec tail -n 50 -f $OUT ;;
  *) sed -n 2,17p "$0"; exit 1 ;;
esac
