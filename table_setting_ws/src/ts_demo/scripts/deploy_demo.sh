#!/bin/bash
# 데스크탑 -> LIMO ~/ts_demo 로 복사 (wego_ws·table_setting_ws 는 건드리지 않음).
# 라이다 주차 코드는 새로 쓰지 않고 feature/aruco-align (PR #56) 의 것을 그대로 가져온다.
set -eu
LIMO=${LIMO:-wego@100.74.196.60}
NAV_REF=${NAV_REF:-origin/feature/aruco-align}
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(git -C "$HERE" rev-parse --show-toplevel)
TMP=$(mktemp -d)
mkdir -p $TMP/ts_demo/nav $TMP/ts_demo/scripts $TMP/ts_demo/config
git -C "$REPO" fetch -q origin
for f in lidar_align.py align_station.py aruco_align.py; do
  git -C "$REPO" show $NAV_REF:table_setting_ws/src/ts_navigation/scripts/$f > $TMP/ts_demo/nav/$f
done
git -C "$REPO" show $NAV_REF:table_setting_ws/src/ts_navigation/config/lidar_align.yaml > $TMP/ts_demo/nav/lidar_align.yaml
cp "$HERE"/demo_runner.py "$HERE"/geom_detect.py "$HERE"/furniture_prior.py "$HERE"/demo.sh "$HERE"/test_demo_fake.py "$HERE"/nav2_client.py "$HERE"/fake_ros_world.py $TMP/ts_demo/scripts/
cp -r "$HERE"/../nav2 $TMP/ts_demo/nav2           # Nav2 설정·launch·BT (nav.backend: nav2 일 때)
cp "$HERE"/../config/demo_runner.yaml $TMP/ts_demo/config/
echo "nav = $NAV_REF $(git -C "$REPO" rev-parse --short $NAV_REF), runner = $(git -C "$REPO" rev-parse --short HEAD)" > $TMP/ts_demo/VERSION
tar -C $TMP -cf - ts_demo | ssh -o BatchMode=yes $LIMO 'mkdir -p ~/ts_demo && tar -C ~ -xf - && cat ~/ts_demo/VERSION'
rm -rf $TMP
