#!/bin/bash
# 데스크탑에서 LIMO 팔 쪽을 다루는 입구 하나 (11/19). Claude·MCP 없이 리드가 터미널에서 바로 쓸 수 있게.
# usage (데스크탑 저장소 어디서나):
#   scripts/limo_arm.sh up            아침 준비: 팔 데몬·손목 노드 올리기(백업 포함) → 확인 → 자동 시작 기록·바뀐 파일 목록. 팔은 움직이지 않는다
#   scripts/limo_arm.sh check         확인만: 컨테이너·드라이버·데몬·rosbridge 9092·손목 노드·/ts/arm/status
#   scripts/limo_arm.sh v <명령..>     손목 노드 명령 (vision_cli.py): 예) v taught_set preset=cup_2 key=look  /  v get object=plate
#   scripts/limo_arm.sh stop          팔 멈춤 (데몬 /ts/arm/stop)
#   scripts/limo_arm.sh torque off    손으로 가르치기: 모터 힘 빼기 — 팔이 떨어지므로 리드가 팔을 잡고 있을 때만 (y 확인)
#   scripts/limo_arm.sh torque on     지금 자세를 목표로 맞춘 뒤 (arm_cli stop) 힘 넣기 — 순서를 바꾸면 팔이 옛 목표로 튄다
#   scripts/limo_arm.sh boot-log      LIMO 자동 시작 기록 (~/ts_boot.log) 끝부분
# 하는 일 / 안 하는 일: wego_ws·apt 안 건드림. 프로세스는 각 스크립트의 PID 파일로만 끈다. 'up' 은 팔 드라이버를 켜지 않는다 (limo_boot.sh 또는 사람이 켬).
set -uo pipefail
LIMO=${LIMO:-wego@100.74.196.60}
SSH=${SSH:-tailscale ssh}
HERE=$(cd "$(dirname "$0")" && pwd)
r() { $SSH "$LIMO" "$@"; }
# 컨테이너 안 ROS 환경: 팔 쪽과 같게 (팀 전용 도메인 53, Fast DDS UDPv4, 이 컴퓨터 안만)
ROSENV='source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=${TS_ROS_DOMAIN_ID:-53} FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset ROS_LOCALHOST_ONLY'

check() {
  echo "== 컨테이너"; r 'docker ps --format "{{.Names}}  {{.Status}}"' || { echo "LIMO 에 닿지 않음 (tailscale status, LIMO 전원)"; return 1; }
  echo "== 팔 드라이버·데몬"
  r 'docker exec open_manipulator bash -c "pgrep -f ros2_control_node >/dev/null && echo 드라이버: 켜짐 || echo 드라이버: 꺼짐; bash /root/ts_sim/scripts/arm_daemon.sh status 2>&1 | head -3"'
  echo "== rosbridge 9092 · 손목 노드"
  r 'docker exec physical_ai_server bash -c "bash /root/rb9092.sh status 2>&1 | head -1; bash /root/ts_vision/scripts/wrist_vision.sh status 2>&1 | head -1"'
  echo "== /ts/arm/status (한 번)"
  r "docker exec physical_ai_server bash -c '$ROSENV; timeout 6 ros2 topic echo --once /ts/arm/status --field data' | head -c 300; echo" || echo "/ts/arm/status 를 못 받음"
}

case "${1:-}" in
  up)
    echo "##### 1/4 자동 시작 기록"; r 'tail -15 ~/ts_boot.log 2>/dev/null || echo "(없음: limo_boot 가 아직 등록 안 됨)"'
    echo "##### 2/4 팔 데몬 올리기 (백업·바뀐 파일 목록 포함)"; bash "$HERE/deploy_arm_daemon.sh" || echo "!! deploy_arm_daemon.sh 실패 (위 줄)"
    echo "##### 3/4 손목 노드 올리기"; bash "$HERE/deploy_wrist_vision.sh" || echo "!! deploy_wrist_vision.sh 실패 (위 줄)"
    echo "##### 4/4 확인"; check
    echo; echo "다음: 새 자동 시작 등록이 아직이면  $SSH $LIMO 'bash ~/ts_sim/scripts/limo_boot.sh install'" ;;
  check) check ;;
  v) shift; [ $# -ge 1 ] || { sed -n 5p "$0"; exit 2; }
     b64=$(python3 -c 'import sys, json, base64; print(base64.b64encode(json.dumps(sys.argv[1:]).encode()).decode())' "$@")
     $SSH -t "$LIMO" "docker exec -it physical_ai_server bash -c '$ROSENV; python3 /root/ts_vision/scripts/vision_cli.py --b64 $b64'" ;;
  stop) r "docker exec physical_ai_server bash -c '$ROSENV; python3 /root/ts_vision/scripts/vision_cli.py stop'" ;;
  torque)
    case "${2:-}" in
      off) read -r -p "모터 힘을 뺍니다. 팔이 떨어지니 리드가 팔을 잡고 있나요? [y/N] " a; [ "$a" = y ] || { echo 취소; exit 1; }
           r "docker exec open_manipulator bash -c '$ROSENV; ros2 service call /dynamixel_hardware_interface/set_dxl_torque std_srvs/srv/SetBool \"{data: false}\"' | tail -2" ;;
      # stop 응답에 유지 자세 q 가 있어야 한다 (q 가 null 이면 관절 상태가 없어 아무것도 안 보낸 것 → 힘을 넣으면 튄다)
      on)  out=$(r 'docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py stop' 2>&1); rc=$?   # 목표를 지금 자세로 (튀지 않게)
           echo "$out" | tail -2
           if [ $rc -ne 0 ] || ! echo "$out" | grep -q '"q": \[' ; then echo "!! 목표를 지금 자세로 맞추지 못함 (데몬 꺼짐? 관절 상태 없음?) → 힘을 넣지 않음 (넣으면 옛 목표로 튄다)"; exit 1; fi
           sleep 0.5
           r "docker exec open_manipulator bash -c '$ROSENV; ros2 service call /dynamixel_hardware_interface/set_dxl_torque std_srvs/srv/SetBool \"{data: true}\"' | tail -2"
           echo "확인: 컨테이너 /tmp/follower.log 에 'Torque ON' (dxl_state 의 torque 값은 믿지 않는다, 11/18)" ;;
      *) echo "torque off | on"; exit 2 ;;
    esac ;;
  boot-log) r 'tail -40 ~/ts_boot.log' ;;
  *) sed -n 2,13p "$0"; exit 2 ;;
esac
