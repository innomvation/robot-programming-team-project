#!/bin/bash
# 팔용 rosbridge (포트 9092) 켜기 / 끄기. LIMO 의 physical_ai_server 컨테이너 (Jazzy, host 네트워크) 안에서 돈다.
# 설명: docs/setup/arm_daemon.md 9-3. 배포: scripts/deploy_arm_daemon.sh 가 /root/rb9092.sh 와 LIMO ~/ts_sense/rb9092.sh 로 복사.
# usage (LIMO 호스트): docker exec physical_ai_server bash /root/rb9092.sh start | stop | status | log
#
# 허용 목록: 데몬 입구 /ts/arm/* (run·traj·stop·result·status) 와 관절 상태만. /leader/* (팔 명령 토픽) 와 /arm_controller/joint_trajectory 는
# 열지 않는다 — 열면 MCP 가 데몬의 검사를 건너뛰고 팔을 직접 움직일 수 있다. 서비스는 ROS MCP 가 목록을 묻는 /rosapi/* 만.
# FASTDDS_BUILTIN_TRANSPORTS=UDPv4: 컨테이너끼리 Fast DDS 공유 메모리로 붙으면 메시지가 안 오는 문제 (11/17) 를 피함.
# RMW·ROS_DOMAIN_ID 는 팔 드라이버와 같아야 한다 (11/16 실물: Fast DDS, 도메인 0 → 11/19 부터 팀 전용 53). 다르면 RB_RMW / RB_DOMAIN 으로 준다.
# 끄기는 PID 파일의 프로세스 그룹만 (이름으로 죽이지 않음 — 이 컨테이너의 다른 rosbridge 를 건드리지 않게).
PORT=${RB_PORT:-9092}
PIDF=/tmp/rb${PORT}.pid
LOGF=/tmp/rb${PORT}.log
TOPICS="['/ts/arm/*', '/joint_states', '/dynamic_joint_states', '/arm_controller/controller_state']"
SERVICES="['/rosapi/*']"
running() { [ -f "$PIDF" ] && kill -0 "$(cat "$PIDF")" 2>/dev/null; }

case "${1:-status}" in
  start)
    if running; then echo "이미 켜져 있음 PID $(cat "$PIDF") (포트 $PORT)"; exit 0; fi
    set +u
    source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
    export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
    export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}   # 이 컴퓨터 안의 노드만 (limo_boot.sh 머리말, 11/19 Jazzy 이전)
    export RMW_IMPLEMENTATION=${RB_RMW:-${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}} ROS_DOMAIN_ID=${RB_DOMAIN:-${ROS_DOMAIN_ID:-53}}
    echo "===== $(date '+%F %T') start port $PORT RMW=$RMW_IMPLEMENTATION DOMAIN=$ROS_DOMAIN_ID" >> "$LOGF"
    # launch 인자로 주면 topics_glob 이 배열로 바뀌어 rosbridge 가 죽는다 (11/18, STRING 이어야 함) -> 문자열 값으로 params 파일
    PRM=/tmp/rb${PORT}_params.yaml
    printf '/**:\n  ros__parameters:\n    port: %s\n    topics_glob: "%s"\n    services_glob: "%s"\n    params_glob: "[]"\n' "$PORT" "$TOPICS" "$SERVICES" > "$PRM"
    setsid nohup bash -c "ros2 run rosapi rosapi_node --ros-args -r __node:=rosapi_$PORT --params-file $PRM & exec ros2 run rosbridge_server rosbridge_websocket --ros-args -r __node:=rosbridge_websocket_$PORT --params-file $PRM" < /dev/null >> "$LOGF" 2>&1 &
    echo $! > "$PIDF"
    sleep 3
    if running; then echo "켜짐 PID $(cat "$PIDF") 포트 $PORT, topics_glob $TOPICS, 로그 $LOGF"
    else echo "켜지지 않음 - 로그:"; tail -20 "$LOGF"; rm -f "$PIDF"; exit 1; fi ;;
  stop)
    if ! running; then echo "안 켜져 있음"; rm -f "$PIDF"; exit 0; fi
    pid=$(cat "$PIDF")
    kill -INT -- -"$pid" 2>/dev/null || kill -INT "$pid"     # setsid 로 만든 그룹 (launch + rosbridge 노드)
    for _ in $(seq 30); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done
    kill -0 "$pid" 2>/dev/null && { kill -TERM -- -"$pid" 2>/dev/null || kill -TERM "$pid"; }
    rm -f "$PIDF"; echo "끔 (PID $pid 그룹)" ;;
  status) if running; then echo "켜짐 PID $(cat "$PIDF") 포트 $PORT"; else echo "안 켜져 있음"; exit 1; fi ;;
  log) tail -n "${2:-40}" "$LOGF" ;;
  *) sed -n 2,11p "$0"; exit 2 ;;
esac
