#!/bin/bash
# 손목 카메라 상주 노드(wrist_vision_node.py) 켜기 / 끄기. LIMO 의 physical_ai_server 컨테이너 안에서 돈다.
# usage (LIMO 호스트): docker exec physical_ai_server bash /root/ts_vision/scripts/wrist_vision.sh start | stop | status | log [줄 수]
# RMW·도메인은 팔용 rosbridge(rb9092.sh)와 같게: Fast DDS, 도메인 0, UDPv4 (공유 메모리로 붙으면 메시지가 안 옴, 11/17).
# 끄기는 PID 파일의 프로세스만 (이름으로 죽이지 않음). 손목 카메라(/dev/video2)는 이 노드가 켜져 있는 동안 다른 프로세스가 못 연다.
HERE=$(cd "$(dirname "$0")" && pwd)
PIDF=/tmp/wrist_vision.pid
LOGF=/tmp/wrist_vision.log
running() { [ -f "$PIDF" ] && kill -0 "$(cat "$PIDF")" 2>/dev/null; }
case "${1:-status}" in
  start)
    if running; then echo "이미 켜져 있음 PID $(cat "$PIDF")"; exit 0; fi
    set +u
    source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
    export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 RMW_IMPLEMENTATION=${RB_RMW:-rmw_fastrtps_cpp} ROS_DOMAIN_ID=${RB_DOMAIN:-53}
    export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}   # 이 컴퓨터 안의 노드만 (limo_boot.sh 머리말, 11/19 Jazzy 이전)
    echo "===== $(date '+%F %T') start" >> "$LOGF"
    setsid nohup ${WV_PYTHON:-/opt/venv/bin/python} -u "$HERE/wrist_vision_node.py" < /dev/null >> "$LOGF" 2>&1 &
    echo $! > "$PIDF"
    sleep 4
    if running; then echo "켜짐 PID $(cat "$PIDF"), 로그 $LOGF"; else echo "켜지지 않음 - 로그:"; tail -20 "$LOGF"; rm -f "$PIDF"; exit 1; fi ;;
  stop)
    if ! running; then echo "안 켜져 있음"; rm -f "$PIDF"; exit 0; fi
    pid=$(cat "$PIDF"); kill -INT "$pid"
    for _ in $(seq 30); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done
    kill -0 "$pid" 2>/dev/null && kill -TERM "$pid"
    rm -f "$PIDF"; echo "끔 (PID $pid)" ;;
  status) if running; then echo "켜짐 PID $(cat "$PIDF")"; else echo "안 켜져 있음"; exit 1; fi ;;
  log) tail -n "${2:-30}" "$LOGF" ;;
  *) sed -n 2,5p "$0"; exit 2 ;;
esac
