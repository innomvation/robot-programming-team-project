#!/usr/bin/env bash
# 11/18 (3) 무작위 시험: 식탁 1·2·식기함 ±0.3 m·±20도 (SEMMAP_RANDOM), 출발 자리·방향 무작위 (SEMMAP_SEED), 센서·바퀴 잡음 (SEMMAP_S2R=1),
# 빠른 실물형 (SCEN_FAST=1), 창 최소화. 1명 세팅 (1번 식탁). 결과: OUTROOT/<번호>/result.txt, 표 = summarize_rand.py OUTROOT
# usage: OUTROOT=/tmp/r ROS_DOMAIN_ID=181 WEBOTS_PORT=1381 bash run_rand_batch.sh 첫번호 끝번호
#   BATCH_MOVES="table1:-1.25,1.0,15" 이면 무작위 대신 그 옮김 (기대 자리에 없을 때 찾기 시험), SEMMAP_PERSIST=1 이면 물체 지도를 다음 번호로 이어 씀
#   무거운 PC 에서 컨트롤러가 안 켜지거나 /clock 이 어긋나 결과가 없으면 같은 번호를 2번까지 다시 띄운다 (retries.txt 에 기록).
HERE=$(cd "$(dirname "$0")" && pwd)
OUTROOT=${OUTROOT:-/tmp/semmap_rand}
mkdir -p "$OUTROOT"
for i in $(seq "$1" "$2"); do
  for TRY in 1 2 3; do
    rm -rf "$OUTROOT/$i"; mkdir -p "$OUTROOT/dump_$i"
    RND=$i; [ -n "$BATCH_MOVES" ] && RND=
    SEMMAP_FLOC_DUMP=$OUTROOT/dump_$i SCEN_CLUTTER_SEED=${CLUTTER_SEED:-$i} SCEN_OUT=$OUTROOT/$i SEMMAP_RANDOM=$RND SEMMAP_MOVES="$BATCH_MOVES" SEMMAP_SEED=$((1000 + i)) SCEN_FAST=1 SCEN_PLATE_VERTICAL=1 SCEN_PEOPLE=1 SCEN_TABLE=1 \
      timeout 1500 bash "$HERE/run_semmap.sh" scenario > /dev/null 2>&1 &
    BP=$!
    sleep 5
    while [ ! -f "$OUTROOT/$i/pids" ] && kill -0 $BP 2>/dev/null; do sleep 2; done
    wait $BP
    # 다시 띄우는 것은 시작 실패(결과 파일 없음·남의 /clock)만. 위치 찾기 실패 등은 결과로 센다
    grep -q "SUMMARY" "$OUTROOT/$i/result.txt" 2>/dev/null && ! grep -q "clock mismatch" "$OUTROOT/$i/result.txt" && break
    echo "$i 다시 ($TRY)" >> "$OUTROOT/retries.txt"
    sleep 5
  done
  echo "$i $(grep -h '^SUMMARY\|SEMMAP truth SUMMARY' "$OUTROOT/$i/result.txt" 2>/dev/null | tr '\n' ' ')" | tee -a "$OUTROOT/summary.txt"
done
