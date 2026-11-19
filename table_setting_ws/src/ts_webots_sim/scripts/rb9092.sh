#!/bin/bash
# 팔용 rosbridge (포트 9092) 켜기 / 끄기. LIMO 의 physical_ai_server 컨테이너 (Jazzy, host 네트워크) 안에서 돈다.
# 설명: docs/setup/arm_daemon.md 9-3. 배포: scripts/deploy_arm_daemon.sh 가 /root/rb9092.sh 와 LIMO ~/ts_sense/rb9092.sh 로 복사.
# usage (LIMO 호스트): docker exec physical_ai_server bash /root/rb9092.sh start | stop | status | log
#
# 허용 목록 (11/19 메인 요청으로 보내기·받기를 나눔, 메인의 9093 rosbridge_app.yaml 과 같은 방식):
#   보내기: 팔 입구 넷만 — /ts/arm/run·traj·stop (데몬이 검사) 와 /ts/arm/vision_req (손목 노드가 검사). /leader/* (팔 명령 토픽) 와
#     /arm_controller/joint_trajectory 는 열지 않는다 — 열면 데몬의 검사를 건너뛰고 팔을 직접 움직일 수 있다.
#   받기: /ts/arm/* 와 관절 상태.  서비스: ROS MCP 가 목록을 묻는 /rosapi/* 만.  액션·파라미터: 아무것과도 안 맞는 이름 = 모두 막음
#     (빈 목록 '[]' 은 판에 따라 '검사 안 함' 이라 안 씀 — 메인 데스크탑 시험).
#   주소: RB_ADDR (limo_boot.sh 가 LIMO 의 Tailscale 주소를 넘김) 에만 묶는다 → 학교 와이파이에서는 9092 에 아예 못 붙는다.
#     RB_ADDR 이 없으면 127.0.0.1 (LIMO 안에서만). 모든 주소로 열려면 RB_ADDR=0.0.0.0 (권하지 않음).
#   rosbridge 는 비밀번호가 없다 — 그래서 주소와 허용 목록으로만 막는다.
# FASTDDS_BUILTIN_TRANSPORTS=UDPv4: 컨테이너끼리 Fast DDS 공유 메모리로 붙으면 메시지가 안 오는 문제 (11/17) 를 피함.
# RMW·ROS_DOMAIN_ID 는 팔 드라이버와 같아야 한다 (11/16 실물: Fast DDS, 도메인 0 → 11/19 부터 팀 전용 53). 다르면 RB_RMW / RB_DOMAIN 으로 준다.
# 끄기는 PID 파일의 프로세스 그룹만 (이름으로 죽이지 않음 — 이 컨테이너의 다른 rosbridge 를 건드리지 않게).
PORT=${RB_PORT:-9092}
PIDF=/tmp/rb${PORT}.pid
LOGF=/tmp/rb${PORT}.log
PUB="['/ts/arm/run', '/ts/arm/traj', '/ts/arm/stop', '/ts/arm/vision_req']"
SUB="['/ts/arm/*', '/joint_states', '/dynamic_joint_states', '/arm_controller/controller_state']"
SERVICES="['/rosapi_${PORT}/*', '/rosapi/*']"   # rosapi 노드 이름이 rosapi_9092 라 서비스가 /rosapi_9092/* (11/19 시험: '/rosapi/*' 만으로는 안 맞았음)
DENY="['/ts/arm_denied_all']"
ADDR=${RB_ADDR:-127.0.0.1}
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
    printf '/**:\n  ros__parameters:\n    port: %s\n    address: "%s"\n    topics_glob: ""\n    topics_pub_glob: "%s"\n    topics_sub_glob: "%s"\n    services_glob: "%s"\n    actions_glob: "%s"\n    params_glob: "%s"\n' \
      "$PORT" "$ADDR" "$PUB" "$SUB" "$SERVICES" "$DENY" "$DENY" > "$PRM"
    setsid nohup bash -c "ros2 run rosapi rosapi_node --ros-args -r __node:=rosapi_$PORT --params-file $PRM & exec ros2 run rosbridge_server rosbridge_websocket --ros-args -r __node:=rosbridge_websocket_$PORT --params-file $PRM" < /dev/null >> "$LOGF" 2>&1 &
    echo $! > "$PIDF"
    sleep 3
    if running; then echo "켜짐 PID $(cat "$PIDF") 주소 $ADDR:$PORT, 보내기 $PUB, 로그 $LOGF"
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
