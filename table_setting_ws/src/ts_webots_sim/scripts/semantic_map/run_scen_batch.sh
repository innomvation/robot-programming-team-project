#!/usr/bin/env bash
# 물체 지도 모드 시나리오를 조건마다 한 번씩 (1명, 1번 식탁, 실물형 + 접시 수직 집기). 결과: OUTROOT/<번호>/result.txt
# usage: OUTROOT=/tmp/x ROS_DOMAIN_ID=174 WEBOTS_PORT=1377 bash run_scen_batch.sh "none" "table1:0.1,0,0" ...
#   조건 = SEMMAP_MOVES 값 ("none" = 안 옮김). 출발은 SEMMAP_SEED = 100 + 번호 (무작위, 방향도 무작위). BATCH_START 로 번호 시작값.
#   무거운 PC 에서 컨트롤러가 안 켜지거나 /clock 이 어긋나 결과가 없으면 같은 조건을 2번까지 다시 띄운다.
HERE=$(cd "$(dirname "$0")" && pwd)
OUTROOT=${OUTROOT:-/tmp/semmap_scen_batch}
i=${BATCH_START:-0}
for c in "$@"; do
  i=$((i + 1))
  mv_=$c; [ "$c" = none ] && mv_=""
  for TRY in 1 2 3; do
    rm -rf "$OUTROOT/$i"
    SCEN_OUT=$OUTROOT/$i SEMMAP_SEED=$((100 + i)) SEMMAP_MOVES="$mv_" SCEN_PLATE_VERTICAL=1 SCEN_PEOPLE=1 SCEN_TABLE=1 \
      timeout 4000 bash "$HERE/run_semmap.sh" scenario > /dev/null 2>&1 &
    sleep 5
    while [ ! -f "$OUTROOT/$i/pids" ]; do sleep 2; done
    read L R < "$OUTROOT/$i/pids"
    while kill -0 $R 2>/dev/null; do sleep 5; done
    kill -TERM -- -$L 2>/dev/null; sleep 3; kill -KILL -- -$L 2>/dev/null
    grep -q "SUMMARY" "$OUTROOT/$i/result.txt" 2>/dev/null && ! grep -q "clock mismatch" "$OUTROOT/$i/result.txt" && break
    echo "$i $c 다시 ($TRY)" >> $OUTROOT/retries.txt
    sleep 5
  done
  echo "$i $c $(grep -h 'SEMMAP truth SUMMARY\|^SUMMARY' $OUTROOT/$i/result.txt 2>/dev/null | tr '\n' ' ')" | tee -a $OUTROOT/summary.txt
done
