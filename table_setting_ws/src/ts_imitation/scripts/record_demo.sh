#!/usr/bin/env bash
# 모방학습 시범 한 번을 rosbag(mcap)으로 녹화한다. 팔 컨테이너 안에서 실행 (omx_ai 텔레오퍼레이션 + wrist_cam_pub.py 가 켜진 상태).
#   bash record_demo.sh start NAME   # 녹화 시작 (백그라운드), NAME 예: cup_000
#   bash record_demo.sh stop         # 녹화 끝 (Ctrl+C 와 같음 -> 파일 마무리)
# 저장: /root/demos/NAME/ (mcap). 영상(JPEG), 리더 명령(=행동), 리더·팔로워 실제 각도.
set +u
D=/root/demos
source /opt/ros/jazzy/setup.bash
case "${1:-}" in
  start)
    mkdir -p $D
    [ -e "$D/$2" ] && { echo "이미 있음: $D/$2"; exit 1; }
    setsid nohup ros2 bag record -s mcap -o "$D/$2" \
      /wrist_cam/image/compressed /leader/joint_trajectory /leader/joint_states /arm_controller/controller_state \
      > /tmp/record_demo.log 2>&1 < /dev/null &
    echo $! > /tmp/record_demo.pid
    sleep 2; grep -E "Recording|Subscribed" /tmp/record_demo.log | tail -5
    echo "REC $2" ;;
  stop)
    p=$(ps -eo pid,cmd | grep "[r]os2 bag record" | awk '{print $1}')   # PID 로 끈다 (pkill -f 쓰지 않음)
    [ -z "$p" ] && { echo "녹화 중 아님"; exit 1; }
    kill -INT $p; for i in $(seq 1 15); do ps -p $p >/dev/null || break; sleep 1; done; ps -p $p >/dev/null && { kill -TERM $p; sleep 3; }; rm -f /tmp/record_demo.pid
    ros2 bag info "$(ls -td $D/*/ | head -1)" 2>/dev/null | grep -E "Duration|Messages|Topic:" ;;
  *) echo "usage: record_demo.sh start NAME | stop" ;;
esac
