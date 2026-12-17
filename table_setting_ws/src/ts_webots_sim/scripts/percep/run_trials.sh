#!/bin/bash
# 인식+계산 집기 시험: 월드 만들기(실물 겉모습 + 마찰 집기 + 오목한 접시) -> Webots(기본 최소화·빠르게) -> percep_trials.py
# usage: run_trials.sh TRIALS.json OUT_DIR [포트]
#   PERCEP_SHOW=1 : 최소화 없이 실시간으로 띄우고, 끝나도 창을 남김 (리드 확인용). PERCEP_SNAP=폴더 : 잰 화면 저장
# ROS 는 안 쓴다 (LIMO 로 아무것도 안 감).
trials=$(realpath $1); out=$2; WPORT=${3:-1301}
S=$(cd "$(dirname "$(realpath "$0")")/../.." && pwd)
mkdir -p $out; out=$(realpath $out)
export SCEN_REAL=1 SCEN_LOOK=real SCEN_PLATE_VERTICAL=${SCEN_PLATE_VERTICAL:-1} WEBOTS_HOME=${WEBOTS_HOME:-/usr/local/webots} DISPLAY=${DISPLAY:-:1}
export ROS_DOMAIN_ID=88 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 $S/scripts/gen_scenario_world.py --out $out/scen.wbt > /dev/null || exit 1
python3 $S/scripts/real_look/make_render_world.py $out/scen.wbt $out/world.wbt --physics > /dev/null || exit 1
# 수저통 Solid 에 DEF 붙이기 (옮기기 시험용, 원본 월드는 그대로)
sed -i -e 's/^Solid { \(translation [^n]*\)name "chopsticks_holder"/DEF CHOPHOLDER Solid { \1name "chopsticks_holder"/' \
       -e 's/^Solid { \(translation [^n]*\)name "spoon_holder"/DEF SPOONHOLDER Solid { \1name "spoon_holder"/' $out/world.wbt
name=$(basename $trials .json)
if [ "$PERCEP_SHOW" = 1 ]; then
  webots --batch --mode=realtime --port=$WPORT --stdout --stderr $out/world.wbt > $out/$name.webots.log 2>&1 & WP=$!
  export PERCEP_KEEP=1
else
  webots --minimize --mode=fast --port=$WPORT --stdout --stderr --batch $out/world.wbt > $out/$name.webots.log 2>&1 & WP=$!
fi
echo "WEBOTS_PID $WP"
sleep 6
$WEBOTS_HOME/webots-controller --port=$WPORT --robot-name=LIMO $S/scripts/percep/percep_trials.py $trials $out/$name.jsonl > $out/$name.log 2>&1
[ "$PERCEP_SHOW" = 1 ] || { kill $WP; wait $WP 2>/dev/null; }
grep -c RESULT $out/$name.log
