#!/usr/bin/env bash
# LIMO ts_apps 컨테이너 안에서 자리 세팅 BT 를 켠다 (11/25 리드: 데스크탑·외부 도움 없이 LIMO 혼자).
#   limo_jazzy.sh bt-up 이 부른다. 주문은 태블릿 앱 /ts/order. 팔 서버(찾기·집기·놓기·접기)는 진짜 (하민 arm_daemon·손목 카메라).
#   흉내 팔 서버 (mock_servers.py) 는 기본으로 켜지 않는다 (11/26 15:49 실물에서 MOCK_ARM 기본값 1 로 흉내 서버가 같이 켜졌음).
#   팔 없이 LIMO 주행만 시험할 때만 MOCK=1 을 직접 붙인다: MOCK=1 bash run_bt_limo.sh (크게 경고를 찍는다). 예전 MOCK_ARM 은 무시한다.
#   기본 (MOCK 아님) 은 진짜 팔 다리 ts_arm_bt_bridge.py 를 같이 켠다 (BT 인터페이스 ↔ 팔 데몬·손목 노드 JSON).
#   ARM_OFF=1 = 팔 끔 (주행만, 팔에 아무것도 안 보냄), SKIP_PICK=1 = 집기·놓기 건너뜀 (scan 은 함). 흉내 서버 없이 쓴다.
# 위치: ~/ts_demo/bt/run_bt_limo.sh (py_bt_ros, ts_task_manager, ws/install(ts_interfaces), pylib(pygame 대역) 가 같은 폴더)
set -e
B=$(cd "$(dirname "$0")" && pwd)
set +u; source /opt/ros/jazzy/setup.bash; source "$B/ws/install/setup.bash"; set -u
export PYTHONPATH="$B/pylib:${PYTHONPATH:-}" SDL_VIDEODRIVER=dummy
ln -sfn "$B/ts_task_manager/scenarios/table_setting" "$B/py_bt_ros/scenarios/table_setting"
# 홈 = 출발 자리 (poses.yaml home, 위치 추정 노드의 map 틀과 같음). 식기함 ①(출발 쪽 긴 면) 고르기에도 쓴다
python3 - "$B" <<'PY'
import sys, yaml, os, math
b = sys.argv[1]
poses = (yaml.safe_load(open(os.path.expanduser('~/.config/ts_demo/poses.yaml'))) or {}).get('poses') or {}
h = poses.get('home') or [0.0, 0.0, 0.0]
p = yaml.safe_load(open(os.path.join(b, 'ts_task_manager/config/places.yaml')))
p['home'] = {'x': float(h[0]), 'y': float(h[1]), 'yaw_deg': math.degrees(float(h[2]))}
yaml.safe_dump(p, open(os.path.join(b, 'places_limo.yaml'), 'w'), allow_unicode=True)
print('홈 (map): %.2f, %.2f, %.0f°' % (h[0], h[1], math.degrees(h[2])))
PY
H=$(python3 -c "import yaml,os;h=(yaml.safe_load(open(os.path.expanduser('~/.config/ts_demo/poses.yaml')))['poses']).get('home',[0,0,0]);print('[%f, %f]'%(h[0],h[1]))")
export TS_PLACES="$B/places_limo.yaml" TS_STAGE_BT="$HOME/ts_demo/nav2/bt/navigate_staging.xml"
export TS_LOG_DIR="$B/runs"
unset TS_FURNITURE                 # 시험 전용 (places.yaml 서는 자리). 실물은 늘 가구 지도
if [ -n "${MOCK_ARM:-}" ]; then
  echo "MOCK_ARM=$MOCK_ARM 은 더 이상 쓰지 않음 (무시). 흉내 팔 서버는 MOCK=1 일 때만 켠다"
  unset MOCK_ARM
fi
# 팔 모드 (11/26 리드): ARM_OFF=1 = 팔 끔 (팔에 아무것도 안 보냄, 주행만), SKIP_PICK=1 = 집기·놓기 건너뜀 (scan 은 함)
#   PLACE_MODE=park_only = 진짜 팔로 집고 자리 옆 주차까지만 (그리퍼 안 엶, 주문당 1개). 기본 arm (= ik, 손목 노드 IK 놓기)
ARM_OFF=${ARM_OFF:-0}; SKIP_PICK=${SKIP_PICK:-0}; PLACE_MODE=${PLACE_MODE:-arm}
export ARM_OFF SKIP_PICK PLACE_MODE
# 12/11 새 흐름: 접시·컵·젓가락은 우리 IK 놓기 (실행기 /place). 빈 목록이면 예전 손목 노드 place
export TS_ARM_BRIDGE_CFG='{"ik_place_objects": ["plate", "cup", "chopsticks"]}'
# 실물 팔 시간 (실행기 demo_runner.yaml: scan 14~17 s + 앞 일 기다림 20 s, get 17 s 이상·다시 잡기 포함 120 s, place 18.6 s)
export TS_CFG="{\"dock\": {\"start_xy\": $H}, \"timeouts_s\": {\"find\": 70.0, \"pick\": 150.0, \"place\": 120.0, \"fold\": 35.0, \"carry\": 35.0}}"
if [ "${MOCK:-0}" = 1 ]; then
  # 흉내 팔 서버와 진짜 팔 다리는 같은 이름 (/ts/find_object …) 을 띄우므로 절대 같이 켜지 않는다
  MOCK_ONLY=find,pick,place,fold,check MOCK_TIME=${MOCK_TIME:-0.5} python3 -u "$B/ts_task_manager/scripts/mock_servers.py" > /tmp/ts_bt_mock.log 2>&1 &
  echo "################################################################"
  echo "###  MOCK=1: 흉내 팔 서버 켬 (pid $!) — 진짜 팔이 움직이지 않음  ###"
  echo "###  찾기·집기·놓기·접기·확인 결과가 모두 가짜. 시연에 쓰지 말 것  ###"
  echo "###  (진짜 팔 다리 ts_arm_bt_bridge 는 안 켬)                    ###"
  echo "################################################################"
  MODE="흉내 팔 서버 (MOCK=1)"
else
  echo "흉내 팔 서버 안 켬 (진짜 팔 서버를 씀)"
  # 다리는 따로 프로세스 묶음 (setsid) 으로: bt-down 의 INT 가 BT 와 다리에 동시에 가면 BT 가 끝나는 동안 다리가 먼저 죽어
  # "carry_arm 없음 → 안전 잠금" 이 찍혔다 (11/26). BT 가 끝난 뒤 아래 trap 이 다리를 끈다
  setsid python3 -u "$B/ts_task_manager/scripts/ts_arm_bt_bridge.py" > /tmp/ts_arm_bridge.log 2>&1 < /dev/null &
  BRIDGE=$!
  trap 'kill -INT $BRIDGE 2>/dev/null || true' EXIT
  if [ "$ARM_OFF" = 1 ]; then MODE="팔 끔 (ARM_OFF=1): 팔에 아무것도 안 보냄, 주행만"
  elif [ "$SKIP_PICK" = 1 ]; then MODE="집기·놓기 건너뜀 (SKIP_PICK=1): scan 은 진짜 팔로 함"
  elif [ "$PLACE_MODE" = park_only ]; then MODE="진짜 팔로 찾기·집기, 놓기 대신 주차만 (PLACE_MODE=park_only, 주문당 1개, 쥔 채 끝)"
  else MODE="진짜 팔 (찾기·집기·IK 놓기)"; fi
  [ -n "${TS_ITEMS:-}" ] && MODE="$MODE / 물건 $TS_ITEMS"
  echo "진짜 팔 다리 ts_arm_bt_bridge 켬 (pid $BRIDGE, 로그 /tmp/ts_arm_bridge.log)"
fi
echo "================================================================"
echo "=== BT 팔 모드: $MODE"
echo "================================================================"
cd "$B/py_bt_ros"
python3 -u main.py --config=scenarios/table_setting/${PICK_CFG:-config_plate_flow.yaml}
