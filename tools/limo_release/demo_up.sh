#!/bin/bash
# 시연판 켜기: snapshot.sh 로 얼려 둔 시연판과 지금 파일이 같은지 확인하고, 고정된 설정으로 한 번에 켠다 (LIMO 호스트에서 실행).
#
#   bash demo_up.sh check   [이름]   지금 파일 vs 시연판 비교만 (바뀐·없는 파일 목록). 아무것도 안 바꿈
#   bash demo_up.sh up      [이름]   (기본) 비교 → 같으면 안 켜진 것만 켜고, 설정이 틀린 손목 카메라·BT 는 다시 켬
#   bash demo_up.sh restart [이름]   우리 노드 (벽 지도·BT·Nav2·위치 추정·손목 카메라·ACT) 를 끄고 up. 팔 드라이버·데몬은 안 끔
#   bash demo_up.sh restore [이름]   바뀐 파일을 시연판으로 되돌림 (지금 파일은 ~/ts_release/dev_backup_시각/ 에 먼저 백업). 노드는 안 건드림
#   DRY=1 bash demo_up.sh up         실행할 명령만 보여 줌
#   FORCE=1 bash demo_up.sh up       파일이 달라도 켬 (실험판으로 켜는 것 — 시연 때는 쓰지 않는다)
# 이름을 안 주면 ~/ts_release 안에서 가장 최근 demo_* 를 쓴다.
# 고정 값은 시연판 폴더의 demo.env (도메인 53, 발견 범위 LOCALHOST, 손목 카메라 by-id, MOCK=0 ARM_OFF=0 SKIP_PICK=0, 벽 지도 켬).
set -u
REL=${TS_RELEASE_DIR:-$HOME/ts_release}
CMD=${1:-up}; NAME=${2:-}
[ -z "$NAME" ] && NAME=$(ls -1dt "$REL"/demo_* 2>/dev/null | head -1 | xargs -r basename)
SNAP=$REL/$NAME
J=$HOME/limo_jazzy/docker/limo_jazzy.sh
ACT_HOST=$HOME/physical_ai_tools/docker/workspace/ts_act
say() { echo "$(date '+%T') $*"; }
run() { if [ "${DRY:-0}" = 1 ]; then echo "[dry] $*"; else bash -c "$*"; fi; }
case "$CMD" in check|up|restart|restore) ;; -h|--help|*) sed -n 2,13p "$0"; exit 0 ;; esac
[ -n "$NAME" ] && [ -f "$SNAP/MANIFEST.md5" ] || { say "시연판이 없음 ($REL/demo_*). 먼저 snapshot.sh"; exit 2; }
set -a; . "$SNAP/demo.env"; set +a

# ---- 비교: 시연판 경로 → 지금 경로. 컨테이너 안 파일은 컨테이너에서 md5
compare() {   # 출력: "바뀜 경로" / "없음 경로" 줄, 마지막에 요약. 종료 코드 0 = 같음
  local tmp; tmp=$(mktemp -d)
  ( cd "$HOME/ts_demo" && find . -type f -print0 | xargs -0 md5sum 2>/dev/null ) > "$tmp/ts_demo"
  ( cd "$HOME/.config/ts_demo" && find . -type f -print0 | xargs -0 md5sum 2>/dev/null ) > "$tmp/config_ts_demo"
  ( cd "$HOME/ts_sim" && find . -type f -print0 | xargs -0 md5sum 2>/dev/null ) > "$tmp/host_ts_sim"
  ( cd "$ACT_HOST" && md5sum ts_act_runner.py ts_act_up.sh 2>/dev/null | sed 's#  #  ./#' ) > "$tmp/ts_act"
  ( md5sum "$J" "$HOME/limo_jazzy/limo_jazzy.env" 2>/dev/null | sed "s#  .*/#  ./#" ) > "$tmp/limo_jazzy"
  docker exec physical_ai_server bash -c 'cd /root/ts_vision && find -L scripts config -type f -print0 | xargs -0 md5sum | sed "s#  #  ./#"' > "$tmp/ts_vision" 2>/dev/null
  docker exec open_manipulator bash -c 'cd /root/ts_sim && find -L scripts config -type f -print0 | xargs -0 md5sum | sed "s#  #  ./#"' > "$tmp/ts_sim" 2>/dev/null
  python3 - "$SNAP/MANIFEST.md5" "$tmp" <<'EOF'
import os, sys
man, tmp = sys.argv[1], sys.argv[2]
live = {}
for top in os.listdir(tmp):
    for line in open(os.path.join(tmp, top), errors='replace'):
        if '  ' in line:
            h, p = line.rstrip('\n').split('  ', 1)
            live[top + '/' + os.path.normpath(p)] = h
changed, missing, n = [], [], 0
for line in open(man):
    h, p = line.rstrip('\n').split('  ', 1)
    p = os.path.normpath(p)
    if p in ('INFO.txt', 'demo.env'):
        continue
    n += 1
    if p not in live:
        missing.append(p)
    elif live[p] != h:
        changed.append(p)
for p in changed: print('바뀜', p)
for p in missing: print('없음', p)
print('비교 %d 개: 바뀜 %d, 없음 %d' % (n, len(changed), len(missing)))
sys.exit(1 if changed or missing else 0)
EOF
  local rc=$?; rm -rf "$tmp"; return $rc
}

# 시연판 경로 → (어디, 지금 경로)
live_of() {
  case "$1" in
    ts_demo/*)        echo "host $HOME/ts_demo/${1#ts_demo/}" ;;
    config_ts_demo/*) echo "host $HOME/.config/ts_demo/${1#config_ts_demo/}" ;;
    host_ts_sim/*)    echo "host $HOME/ts_sim/${1#host_ts_sim/}" ;;
    ts_act/*)         echo "host $ACT_HOST/${1#ts_act/}" ;;
    limo_jazzy/limo_jazzy.sh)  echo "host $J" ;;
    limo_jazzy/limo_jazzy.env) echo "host $HOME/limo_jazzy/limo_jazzy.env" ;;
    ts_vision/*)      echo "physical_ai_server /root/ts_vision/${1#ts_vision/}" ;;
    ts_sim/*)         echo "open_manipulator /root/ts_sim/${1#ts_sim/}" ;;
  esac
}

restore() {
  local out bk; out=$(compare); echo "$out" | tail -1
  [ "$(echo "$out" | grep -cE '^(바뀜|없음) ')" = 0 ] && { say "이미 시연판과 같음"; return 0; }
  bk=$REL/dev_backup_$(date +%m%d_%H%M%S)
  say "지금 파일 백업 → $bk, 그다음 시연판으로 되돌림"
  echo "$out" | grep -E '^(바뀜|없음) ' | while read -r kind p; do
    read -r where dst <<< "$(live_of "$p")"
    [ -z "$where" ] && continue
    if [ "$where" = host ]; then
      [ "$kind" = 바뀜 ] && run "mkdir -p '$(dirname "$bk/$p")' && cp -a '$dst' '$bk/$p'"
      run "mkdir -p '$(dirname "$dst")' && cp -a '$SNAP/$p' '$dst' && chmod u+w '$dst'"
    else
      [ "$kind" = 바뀜 ] && run "mkdir -p '$(dirname "$bk/$p")' && docker exec $where cat '$dst' > '$bk/$p'"
      run "docker exec $where mkdir -p '$(dirname "$dst")' && docker cp '$SNAP/$p' '$where:$dst'"
    fi
    echo "  $kind → 되돌림: $p"
  done
  say "되돌림 끝. 켜져 있는 노드는 옛 코드로 돌고 있으니: bash $0 restart $NAME"
}

# 손목 카메라 노드가 시연판 설정 (by-id 장치, 발견 범위, 도메인) 으로 떠 있나. 아니면 이유를 찍고 1
wrist_ok() {
  local want env; want=$(readlink -f "$WV_DEV_BYID" 2>/dev/null)
  [ -n "$want" ] || { say "손목 카메라 장치가 없음 ($WV_DEV_BYID) → USB 확인"; return 2; }
  env=$(docker exec physical_ai_server bash -c 'p=$(cat /tmp/wrist_vision.pid 2>/dev/null); [ -n "$p" ] && tr "\0" "\n" < /proc/$p/environ' 2>/dev/null)
  [ -n "$env" ] || { say "손목 카메라 노드 꺼짐"; return 1; }
  local dev; dev=$(echo "$env" | sed -n 's/^WV_DEV=//p')
  [ "$(readlink -f "${dev:-/dev/video0}")" = "$want" ] || { say "손목 카메라 노드 장치 틀림: WV_DEV='${dev}' (써야 할 것 $want)"; return 1; }
  echo "$env" | grep -qx "ROS_AUTOMATIC_DISCOVERY_RANGE=$TS_DISCOVERY" || { say "손목 카메라 노드 발견 범위 틀림"; return 1; }
  echo "$env" | grep -qx "ROS_DOMAIN_ID=$TS_ROS_DOMAIN_ID" || { say "손목 카메라 노드 도메인 틀림"; return 1; }
  return 0
}
wrist_start() {
  local dev; dev=$(readlink -f "$WV_DEV_BYID")
  run "docker exec -e ROS_AUTOMATIC_DISCOVERY_RANGE=$TS_DISCOVERY -e ROS_DOMAIN_ID=$TS_ROS_DOMAIN_ID -e RB_DOMAIN=$TS_ROS_DOMAIN_ID -e WV_DEV=$dev physical_ai_server bash /root/ts_vision/scripts/wrist_vision.sh start"
}
wrist_stop() { run "docker exec physical_ai_server bash /root/ts_vision/scripts/wrist_vision.sh stop"; }

act_ok() { docker exec physical_ai_server bash -c 'curl -s -m3 127.0.0.1:${ACT_PORT:-8765}/health' 2>/dev/null | grep -q '"ok": true'; }
act_stop() { run "docker exec physical_ai_server bash -c 'p=\$(cat /workspace/ts_act/runner.pid 2>/dev/null); [ -n \"\$p\" ] && kill \$p 2>/dev/null; rm -f /workspace/ts_act/runner.pid; echo ACT 끔'"; }

bt_env_ok() {   # 떠 있는 BT 가 MOCK·ARM_OFF·SKIP_PICK 시연 값인가
  local env; env=$(docker exec ts_apps bash -c 'p=$(cat /tmp/ts_bt.pid 2>/dev/null); [ -n "$p" ] && tr "\0" "\n" < /proc/$p/environ' 2>/dev/null)
  [ -n "$env" ] || return 1
  for k in MOCK ARM_OFF SKIP_PICK; do
    v=$(echo "$env" | sed -n "s/^$k=//p"); [ "${v:-0}" = "${!k}" ] || { say "BT 설정 틀림: $k=${v:-0} (시연 값 ${!k})"; return 1; }
  done
  for k in PLACE_MODE TS_ITEMS; do
    v=$(echo "$env" | sed -n "s/^$k=//p"); [ "$v" = "${!k}" ] || { say "BT 설정 틀림: $k='$v' (시연 값 '${!k}')"; return 1; }
  done
}

WR='p=$(cat /tmp/ts_wall_reloc.pid 2>/dev/null); [ -n "$p" ] && kill -0 $p 2>/dev/null'
wall_start() {
  run "docker exec -e ROS_DOMAIN_ID=$TS_ROS_DOMAIN_ID ts_apps bash -c '$WR && { echo 벽 지도 이미 켜짐; exit 0; }; source /opt/ros/jazzy/setup.bash; cd $HOME/ts_demo/nav2; setsid nohup python3 -u ts_wall_reloc.py > /tmp/ts_wall_reloc.log 2>&1 < /dev/null & echo \$! > /tmp/ts_wall_reloc.pid; sleep 3; $WR && echo 벽 지도 켜짐 || { echo 벽 지도 안 켜짐; tail -5 /tmp/ts_wall_reloc.log; }'"
}
wall_stop() { run "docker exec ts_apps bash -c 'p=\$(cat /tmp/ts_wall_reloc.pid 2>/dev/null); [ -n \"\$p\" ] && kill -INT \$p 2>/dev/null; rm -f /tmp/ts_wall_reloc.pid; echo 벽 지도 끔'"; }

up() {
  say "===== 시연판 켜기: $SNAP"
  if ! compare > /tmp/ts_demo_up_compare.txt; then
    tail -1 /tmp/ts_demo_up_compare.txt; grep -E '^(바뀜|없음) ' /tmp/ts_demo_up_compare.txt | head -15
    if [ "${FORCE:-0}" = 1 ]; then say "FORCE=1: 시연판과 다른 파일로 켬 (= 실험판)"
    else say "시연판과 파일이 다름 → 안 켬. 되돌리기: bash $0 restore $NAME / 그래도 켜기: FORCE=1"; return 2; fi
  else tail -1 /tmp/ts_demo_up_compare.txt; fi
  for c in limo_jazzy ts_apps open_manipulator physical_ai_server; do
    docker exec $c true 2>/dev/null || { say "$c 컨테이너 꺼짐 → bash $J boot 먼저"; return 2; }
  done

  say "1) 팔 쪽 (zenoh·팔 드라이버·데몬·rosbridge·손목 카메라, 켜진 것은 건너뜀)"
  run "TS_ROS_DOMAIN_ID=$TS_ROS_DOMAIN_ID TS_DISCOVERY=$TS_DISCOVERY bash $HOME/ts_sim/scripts/limo_boot.sh arm"
  if ! wrist_ok; then say "손목 카메라 노드를 시연 설정으로 다시 켬"; wrist_stop; wrist_start; [ "${DRY:-0}" = 1 ] || wrist_ok || return 2; fi

  say "2) ACT 실행기"
  if act_ok; then say "ACT 이미 켜짐"; else
    run "docker exec -d physical_ai_server sh /workspace/ts_act/ts_act_up.sh"
    if [ "${DRY:-0}" != 1 ]; then
      for _ in $(seq 60); do act_ok && break; sleep 2; done
      act_ok && say "ACT 켜짐" || { say "ACT 가 120 s 안에 안 뜸 (/workspace/ts_act/runner.log)"; return 2; }
    fi
  fi

  say "3) 위치 추정 → Nav2 → BT (limo_jazzy.sh, 켜진 것은 건너뜀)"
  run "bash $J loc-up" || return 2
  run "NAV2_DOCKING=$NAV2_DOCKING bash $J nav2-up" || return 2
  if docker exec ts_apps bash -c 'p=$(cat /tmp/ts_bt.pid 2>/dev/null); [ -n "$p" ] && kill -0 $p' 2>/dev/null && ! bt_env_ok; then
    say "BT 가 실험 설정으로 떠 있음 → 끄고 시연 설정으로"; run "bash $J bt-down"
  fi
  run "env -u TS_ITEMS -u PLACE_MODE MOCK=$MOCK ARM_OFF=$ARM_OFF SKIP_PICK=$SKIP_PICK ${TS_ITEMS:+TS_ITEMS=$TS_ITEMS} ${PLACE_MODE:+PLACE_MODE=$PLACE_MODE} bash $J bt-up"

  if [ "${WALL_RELOC:-1}" = 1 ]; then say "4) 벽 지도 위치 찾기"; wall_start; fi

  say "===== 확인"
  [ "${DRY:-0}" = 1 ] && return 0
  wrist_ok && say "손목 카메라: 시연 설정 맞음"
  act_ok && say "ACT: 켜짐"
  bt_env_ok && say "BT: 시연 설정 맞음 (MOCK=$MOCK ARM_OFF=$ARM_OFF SKIP_PICK=$SKIP_PICK)"
  docker exec ts_apps bash -c "$WR" && say "벽 지도: 켜짐"
  say "LIMO 를 출발 자리에 두고 태블릿에서 위치가 맞는지 본 뒤 주문"
}

case "$CMD" in
  check) compare; exit $? ;;
  restore) restore ;;
  up) up ;;
  restart)
    say "우리 노드 끄기 (팔 드라이버·데몬은 그대로)"
    wall_stop; run "bash $J bt-down"; run "bash $J nav2-down"; run "bash $J loc-down"; wrist_stop; act_stop
    up ;;
esac
