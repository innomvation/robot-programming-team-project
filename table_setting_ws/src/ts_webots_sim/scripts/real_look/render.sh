#!/bin/bash
# 같은 자세 렌더 한 번: Webots(최소화, fast) 로 렌더 월드를 열고 pose_render.py 로 작업 목록을 찍은 뒤 닫는다.
# usage: render.sh RENDER_WORLD.wbt JOBS.json LOG   (PORT 기본 1290, DISPLAY 기본 :1)
#   렌더 월드 = make_render_world.py 로 시나리오 월드에서 만든 것, JOBS = make_jobs.py
W=$(realpath $1); J=$(realpath $2); LOG=$3; PORT=${PORT:-1290}
export WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots} DISPLAY=${DISPLAY:-:1}
webots --minimize --mode=${WMODE:-fast} --port=$PORT --stdout --stderr --batch "$W" > $LOG.webots 2>&1 & WP=$!
sleep 6
$WEBOTS_HOME/webots-controller --port=$PORT --robot-name=LIMO "$(dirname "$(realpath "$0")")/pose_render.py" "$J" > $LOG 2>&1
kill $WP; wait $WP 2>/dev/null
tail -2 $LOG
