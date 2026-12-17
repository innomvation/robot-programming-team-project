#!/bin/bash
# 닫힌 고리 맛보기: 정책 서버(ts_imitation act_server.py, 실행만) + Webots(최소화, 물리 켠 실물 겉모습 월드) + closed_loop.py
# usage: run_closed_loop.sh NAME MODEL_DIR WORLD.wbt TRIALS.json OUT_DIR ["서버 인자"] ["실행기 환경변수"]
#   WORLD = make_render_world.py SCEN_2SEAT_REAL.wbt OUT.wbt --physics,  TRIALS = closed_loop.py 주석
# ROS 는 안 쓰지만 규칙대로 ROS_DOMAIN_ID(0 아님) + LOCALHOST 로 둔다 (LIMO 로 아무것도 안 감).
name=$1; model=$2; world=$(realpath $3); trials=$(realpath $4); out=$5; sargs=$6; cenv=$7
SPORT=${SPORT:-5571}; WPORT=${WPORT:-1291}
mkdir -p $out; out=$(realpath $out)
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots} DISPLAY=${DISPLAY:-:1}
SCRIPTS=${IMIT_SCRIPTS:-$HOME/rpt-rl-ppo/table_setting_ws/src/ts_imitation/scripts}
sed "s/MODEL/$name/g" $trials > $out/t_$name.json
$HOME/lerobot-venv/bin/python $SCRIPTS/act_server.py $model --port $SPORT $sargs > $out/$name.server.log 2>&1 & SP=$!
for i in $(seq 120); do grep -q "server on" $out/$name.server.log && break; sleep 1; done
webots --minimize --mode=fast --port=$WPORT --stdout --stderr --batch $world > $out/$name.webots.log 2>&1 & WP=$!
sleep 6
env $cenv $WEBOTS_HOME/webots-controller --port=$WPORT --robot-name=LIMO "$(dirname "$(realpath "$0")")/closed_loop.py" \
  $SPORT $out/t_$name.json $out/results.jsonl > $out/$name.cl.log 2>&1
kill $WP $SP; wait $WP $SP 2>/dev/null
grep RESULT $out/$name.cl.log
