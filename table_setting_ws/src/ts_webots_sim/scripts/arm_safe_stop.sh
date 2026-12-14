#!/bin/bash
# 팔을 끄기 전에 천천히 내려놓는다 (LIMO 호스트에서 실행). 11/19 메인 요청: 드라이버를 끄면 모터 힘이 빠져 팔이 떨어졌다
# (접힌 자세 joint2 −0.78 → 힘 없이 쉬는 자세 −2.0 으로 툭). 컵·사람·팔이 다칠 수 있다.
#
# 순서: ① 데몬 상태 확인 (바쁘면 stop → 데몬이 접기를 끝낼 때까지 기다림)
#       ② 무언가 쥐고 있으면 그만둠 (먼저 놓기)
#       ③ 내려놓기 자세 REST_Q 로 천천히 (REST_T 초) → 도착 확인
#       ④ --kill 이면 손목 노드 → rosbridge 9092 → 데몬 → 팔 드라이버 순서로 끈다 (드라이버가 꺼질 때 힘이 빠진다)
#
# 내려놓기 자세: 11/19 21:29 드라이버를 끄고 다시 켰을 때 힘 없이 쉰 자세를 그대로 읽은 값 [-0.015, -1.657, 1.689, 1.146, 0.015] 에
#   맞춘다 (joint3 은 한계 1.675 안으로 1.66). 그래서 끌 때 남는 낙하는 관절마다 0.03 rad 안이다 (전에는 접힌 자세 joint2 −0.78 에서 떨어짐).
#   그 전 기록의 −2.0 은 ID12 한계를 바꾸기 전 값으로 보인다 (확인 필요).
#   REST_Q 를 받침 위 다른 자세로 바꾸려면 환경 변수 ARM_REST_Q (관절 5개, rad).
#
# usage:  bash arm_safe_stop.sh            내려놓기만 (드라이버는 켜 둠)
#         bash arm_safe_stop.sh --kill     내려놓고 팔 쪽 프로세스를 끈다 (limo_boot.sh restart-arm 이 부름)
#         --force                          데몬이 없거나·쥐고 있거나·내려놓기가 거부돼도 끈다 (리드가 팔을 손으로 받치고 있을 때만)
# 종료 코드: 0 성공, 3 데몬 없음, 4 쥐고 있음, 5 내려놓기 거부·실패
set -u
REST_Q=${ARM_REST_Q:-[0.0,-1.64,1.66,1.15,0.0]}
REST_T=${ARM_REST_T:-6.0}
KILL=0; FORCE=0
for a in "$@"; do case "$a" in --kill) KILL=1 ;; --force) FORCE=1 ;; *) echo "모르는 인자 $a"; exit 2 ;; esac; done
say() { echo "$(date '+%F %T') [safe_stop] $*"; }
cli() { docker exec open_manipulator bash -c "cd /root/ts_sim/scripts && python3 arm_cli.py --json --timeout 60 $*" 2>/dev/null; }
field() { python3 -c "import sys, json
try: d = json.loads(sys.stdin.read().strip().splitlines()[-1])
except Exception: sys.exit(1)
v = d
for k in sys.argv[1].split('.'):
    v = v.get(k) if isinstance(v, dict) else None
print(json.dumps(v))" "$1"; }
fail() { say "$2"; if [ $FORCE = 1 ]; then say "--force: 그래도 계속"; else exit "$1"; fi; }

moved=0
st=$(cli status)
if [ -z "$st" ] || [ "$(echo "$st" | field alive)" != true ]; then
  if docker exec open_manipulator pgrep -f ros2_control_node >/dev/null; then
    fail 3 "데몬이 응답하지 않아 팔을 천천히 내려놓을 수 없음 → 팔을 손으로 받친 뒤 --force 로"
  else
    say "팔 드라이버가 이미 꺼져 있음 (내려놓을 것 없음)"
  fi
else
  if [ "$(echo "$st" | field busy)" = true ]; then
    say "팔이 움직이는 중 → stop, 데몬이 접기를 끝낼 때까지 기다림"
    cli stop >/dev/null
    for _ in $(seq 60); do [ "$(cli status | field busy)" = false ] && break; sleep 1; done
  fi
  g=$(cli status | field g)
  if python3 -c "import sys; g=float(sys.argv[1]); sys.exit(0 if 0.2 < g < 0.55 else 1)" "$g" 2>/dev/null; then
    fail 4 "그리퍼 $g: 무언가 쥐고 있음 → 먼저 놓고 (overview_place / place) 다시"
  fi
  say "내려놓기 자세 $REST_Q 로 ${REST_T} s"
  out=$(cli run "'A $REST_T $REST_Q'"); code=$?
  if [ $code = 0 ]; then
    moved=1; say "내려놓기 도착: q $(cli status | field q)"
  else
    fail 5 "내려놓기 실패·거부 (코드 $code): $(echo "$out" | tail -1 | cut -c1-200)"
  fi
fi

[ $KILL = 1 ] || { say "끝 (드라이버는 켜 둠)"; exit 0; }
say "손목 노드 → rosbridge 9092 → 데몬 → 팔 드라이버 순서로 끔"
docker exec physical_ai_server bash /root/ts_vision/scripts/wrist_vision.sh stop 2>&1 | tail -1
docker exec physical_ai_server bash /root/rb9092.sh stop 2>&1 | tail -1
docker exec open_manipulator bash /root/ts_sim/scripts/arm_daemon.sh stop 2>&1 | tail -1
for p in $(docker exec open_manipulator pgrep -f "ros2 launch open_manipulator_bringup omx_f_follower_ai"); do docker exec open_manipulator kill -INT "$p"; done
sleep 3
for p in $(docker exec open_manipulator pgrep -f ros2_control_node); do docker exec open_manipulator kill -INT "$p"; done
for _ in $(seq 20); do docker exec open_manipulator pgrep -f "ros2_control_node|follower_ai" >/dev/null || break; sleep 1; done
if docker exec open_manipulator pgrep -f "ros2_control_node|follower_ai" >/dev/null; then say "드라이버가 20 s 안에 안 꺼짐 (PID 확인)"; exit 1; fi
say "팔 쪽 꺼짐 (내려놓기 $([ $moved = 1 ] && echo 함 || echo 안 함))"
