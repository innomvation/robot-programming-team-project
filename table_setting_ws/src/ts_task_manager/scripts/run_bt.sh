#!/usr/bin/env bash
# 자리 세팅 BT 실행. py_bt_ros (~/py_bt_ros 또는 PY_BT_ROS) 의 scenarios/ 에 이 시나리오를 링크하고 main.py 를 돌린다.
# 미리: table_setting_ws 에서 colcon build --packages-select ts_interfaces
set -e
HERE=$(cd "$(dirname "$0")/.." && pwd)
WS=$(cd "$HERE/../.." && pwd)
PY_BT_ROS=${PY_BT_ROS:-$HOME/py_bt_ros}
[ -f "$PY_BT_ROS/main.py" ] || { echo "py_bt_ros 없음: $PY_BT_ROS (PY_BT_ROS 로 지정)"; exit 1; }
set +u; source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash; source "$WS/install/setup.bash"; set -u 2>/dev/null || true
ln -sfn "$HERE/scenarios/table_setting" "$PY_BT_ROS/scenarios/table_setting"
cd "$PY_BT_ROS"
exec python3 -u main.py --config=scenarios/table_setting/config.yaml
