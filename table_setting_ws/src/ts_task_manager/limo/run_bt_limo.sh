#!/usr/bin/env bash
# LIMO ts_apps 컨테이너 안에서 자리 세팅 BT 를 켠다 (11/25 리드: 데스크탑·외부 도움 없이 LIMO 혼자).
#   limo_jazzy.sh bt-up 이 부른다. 주문은 태블릿 앱 /ts/order. 팔 서버(찾기·집기·놓기)가 아직 없으면 MOCK_ARM=1 로 흉내 서버를 같이 켠다.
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
export TS_CFG="{\"dock\": {\"start_xy\": $H}}"
export TS_LOG_DIR="$B/runs"
if [ "${MOCK_ARM:-1}" = 1 ]; then
  MOCK_ONLY=find,pick,place,fold,check MOCK_TIME=${MOCK_TIME:-0.5} python3 -u "$B/ts_task_manager/scripts/mock_servers.py" > /tmp/ts_bt_mock.log 2>&1 &
  echo "팔 흉내 서버 (찾기·집기·놓기·접기·확인) pid $!"
fi
cd "$B/py_bt_ros"
exec python3 -u main.py --config=scenarios/table_setting/config.yaml
