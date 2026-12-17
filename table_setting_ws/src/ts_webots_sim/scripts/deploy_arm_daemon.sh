#!/bin/bash
# 데스크탑에서 한 번에: 팔 데몬 코드를 LIMO 컨테이너에 올리고, 데몬과 팔용 rosbridge(9092) 를 켜고, 확인한다.
# 설명·확인 순서: docs/setup/arm_daemon.md 9-7.
# usage (데스크탑 저장소 어디서나):
#   scripts/deploy_arm_daemon.sh            올리기 + 데몬 켜기 + rosbridge 9092 켜기 + 확인
#   scripts/deploy_arm_daemon.sh --dry      데몬을 DRY_RUN 으로 (아무것도 안 보냄) — 실물 첫 연결 때 먼저
#   scripts/deploy_arm_daemon.sh copy       올리기만
#   scripts/deploy_arm_daemon.sh check      확인만 (데몬 status, /ts/arm/status 한 번, rosbridge 포트)
#   scripts/deploy_arm_daemon.sh stop       데몬·rosbridge 9092 끄기 (시연 전에 꼭)
# 하는 일 / 안 하는 일:
#   - LIMO ~/ts_sim 과 open_manipulator:/root/ts_sim 에 scripts·config 를 덮어 쓴다 (wego_ws 는 건드리지 않음)
#   - rb9092.sh 를 LIMO ~/ts_sense/ 와 physical_ai_server:/root/ 에 복사
#   - 팔 드라이버(omx_f_follower_ai)는 켜지 않는다 — 리드가 있을 때 사람이 켠다 (limo_omx_teleop.md). 드라이버가 없으면 데몬을 켜지 않고 멈춘다
#   - apt/dpkg/pip 안 씀. 프로세스는 각 스크립트의 PID 파일로만 끈다
set -euo pipefail
LIMO=${LIMO:-wego@100.74.196.60}
SSH=${SSH:-tailscale ssh}
PKG=$(cd "$(dirname "$0")/.." && pwd)
MODE=${1:-up}
DRY=0
[ "$MODE" = --dry ] && { DRY=1; MODE=up; }

r() { $SSH "$LIMO" "$@"; }

reach() {
  echo "== LIMO 연결 ($LIMO)"
  r 'echo ok; docker ps --format "{{.Names}}" | tr "\n" " "; echo' || { echo "LIMO 에 닿지 않음 (tailscale status / LIMO 전원)"; exit 1; }
}

backup_and_list() {      # $1 = 이름. 올리기 전에 LIMO 의 지금 파일을 ~/ts_backup/<날짜>_<이름>_*.tgz 로 남기고, 지난번 올린 커밋 이후 바뀐 파일 목록을 보여 준다
  local stamp; stamp=$(date +%Y%m%d_%H%M%S)
  r "mkdir -p ~/ts_backup; for d in ~/ts_sim ~/ts_vision_src ~/ts_vision_teach ~/ts_sense; do [ -d \$d ] && tar -C \$(dirname \$d) -czf ~/ts_backup/${stamp}_$1_\$(basename \$d).tgz \$(basename \$d); done
     for c in open_manipulator:/root/ts_sim physical_ai_server:/root/ts_vision; do n=\${c%%:*}; p=\${c#*:}; docker exec \$n test -d \$p && docker exec \$n tar -C \$(dirname \$p) -czf - \$(basename \$p) > ~/ts_backup/${stamp}_$1_\$n.tgz; done
     ls ~/ts_backup | grep ${stamp} | tr '\n' ' '; echo" | sed 's/^/백업: /'
  local prev; prev=$(r "cat ~/ts_sim/DEPLOYED 2>/dev/null | head -1" 2>/dev/null | awk '{print $1}')
  local head; head=$(git -C "$PKG" rev-parse --short HEAD)
  if [ -n "$prev" ] && git -C "$PKG" cat-file -e "$prev" 2>/dev/null; then
    echo "== 지난번 올린 $prev 이후 바뀐 파일 (→ $head):"; git -C "$PKG" diff --stat "$prev" HEAD -- . | tail -20
  else
    echo "== 지난번 올린 커밋 기록 없음 (이번 $head)"
  fi
  [ -z "$(git -C "$PKG" status --porcelain -- .)" ] || echo "주의: 커밋 안 한 변경이 있음 — 그 내용도 같이 올라감: $(git -C "$PKG" status --porcelain -- . | tr '\n' ' ')"
  r "mkdir -p ~/ts_sim && echo '$head $(date +%F_%T) $1' > ~/ts_sim/DEPLOYED"
}

copy() {
  echo "== 코드 올리기 → LIMO ~/ts_sim → open_manipulator:/root/ts_sim"
  backup_and_list arm
  tar -C "$PKG" --exclude=__pycache__ -czf - scripts config | r 'mkdir -p ~/ts_sim && tar -C ~/ts_sim -xzf - && echo "LIMO ~/ts_sim 갱신"'
  r 'docker exec open_manipulator mkdir -p /root/ts_sim && docker cp ~/ts_sim/. open_manipulator:/root/ts_sim/ && echo "컨테이너 /root/ts_sim 갱신"'
  r 'mkdir -p ~/ts_sense && cp ~/ts_sim/scripts/rb9092.sh ~/ts_sense/rb9092.sh && docker cp ~/ts_sense/rb9092.sh physical_ai_server:/root/rb9092.sh && echo "rb9092.sh 복사"'
  r 'docker exec open_manipulator python3 -c "import sys; sys.path.insert(0, \"/root/ts_sim/scripts\"); import arm_traj; sys.exit(0 if all(w is None for _, w, _ in arm_traj.check_all_presets([0,-1.68,1.67,1.2,0], arm_traj.settings())) else 1)" && echo "시퀀스 파일 검사 OK (컨테이너 python)"'
}

up() {
  echo "== 팔 드라이버 확인"
  if ! r 'docker exec open_manipulator pgrep -f ros2_control_node >/dev/null'; then
    echo "팔 드라이버(ros2_control_node)가 없다. 리드 입회 하에 follower_ai 를 먼저 켜고 다시 실행 (limo_omx_teleop.md, arm_daemon.md 8절)"
    exit 2
  fi
  echo "== 데몬 켜기 (DRY_RUN=$DRY)"
  r "docker exec -e DRY_RUN=$DRY open_manipulator bash /root/ts_sim/scripts/arm_daemon.sh restart"
  echo "== rosbridge 9092 켜기 (드라이버와 같은 RMW·도메인)"
  envs=$(r 'docker exec open_manipulator bash -c "tr \"\\0\" \"\\n\" < /proc/\$(pgrep -f ros2_control_node | head -1)/environ | grep -E \"^(RMW_IMPLEMENTATION|ROS_DOMAIN_ID)=\""' || true)
  rmw=$(echo "$envs" | sed -n 's/^RMW_IMPLEMENTATION=//p'); dom=$(echo "$envs" | sed -n 's/^ROS_DOMAIN_ID=//p')
  echo "드라이버: RMW=${rmw:-(기본 fastrtps)} DOMAIN=${dom:-53}"
  tsip=$(r "ip -4 -o addr show tailscale0 | awk '{print \$4}' | cut -d/ -f1 | head -1" 2>/dev/null)   # 9092 는 Tailscale 주소에만 (rb9092.sh 머리말)
  r "docker exec -e RB_RMW=${rmw:-rmw_fastrtps_cpp} -e RB_DOMAIN=${dom:-53} -e RB_ADDR=$tsip physical_ai_server bash /root/rb9092.sh start"
}

check() {
  echo "== 확인"
  r 'docker exec open_manipulator bash /root/ts_sim/scripts/arm_daemon.sh status' | grep -E "^(alive|dry|rmw|domain|arm_subscribers|src|state_age_s|q|g|busy|locked|lock_reasons|alarm):" || true
  r 'docker exec physical_ai_server bash /root/rb9092.sh status' || true
  r 'docker exec physical_ai_server bash -c "source /opt/ros/jazzy/setup.bash; export FASTDDS_BUILTIN_TRANSPORTS=UDPv4; timeout 5 ros2 topic echo --once /ts/arm/status --field data" | head -c 300; echo' \
    || echo "/ts/arm/status 를 physical_ai_server 에서 못 받음 → RMW·도메인 확인 (arm_daemon.md 2절)"
  if command -v nc >/dev/null; then nc -z -w 3 "${LIMO#*@}" 9092 && echo "데스크탑 → 9092 열림" || echo "데스크탑 → 9092 안 열림"; fi
  echo "다음: Claude Code ROS MCP connect_to_robot ws://${LIMO#*@}:9092 → arm_daemon.md 9-6 사용 카드"
}

stopall() {
  r 'docker exec open_manipulator bash /root/ts_sim/scripts/arm_daemon.sh stop' || true
  r 'docker exec physical_ai_server bash /root/rb9092.sh stop' || true
}

case "$MODE" in
  up) reach; copy; up; check ;;
  copy) reach; copy ;;
  check) check ;;
  stop) stopall ;;
  *) sed -n 2,15p "$0"; exit 2 ;;
esac
