#!/bin/bash
# 번갈아 여러 회차를 돌리고 매 회차 끝에 그리퍼 열기 + 원위치 (사용자 규칙 11/26: "매 회차 끝나면 그냥 원위치, 그리퍼도 풀고").
# usage: series.sh "라벨:모델키:horizon ..."   모델키: over | full | plate     예) series.sh "full420:full:420 over360:over:360"
# 멈추는 경우: 접근이 안 됨 (컵이 안 보임 포함), 경보, 팔이 접힌 자세가 아님 → 이유를 찍고 끝낸다 (컵을 다시 놓은 뒤 다시 실행)
set -u
D=$HOME/limo_run; M_OVER=$HOME/Downloads/act_cup_over_chunk600_model_1126/models; M_FULL=$HOME/Downloads/act_cup_full_chunk600_model_1126/models; M_PLATE=$HOME/Downloads/act_close_plate_full_chunk600_model_1125/models
for item in $1; do
  IFS=: read LABEL KEY HZ <<< "$item"
  case "$KEY" in over) MD=$M_OVER;; full) MD=$M_FULL;; plate) MD=$M_PLATE;; *) echo "모르는 모델키 $KEY"; exit 9;; esac
  KIND=cup; REF=1; [ "$KEY" = plate ] && { KIND=plate; REF=0; }
  echo "################ $LABEL ($(date +%T))"
  OUT=$($D/cup_trial.sh "$LABEL" "$MD" "$HZ" 0 $REF $KIND leftmost 2>&1)
  echo "$OUT" | grep -E "^  스캔|^보정 [0-9]|보정 완료|보정 중단|보정 실패|스텝 [0-9]+ \(|^끝 팔 상태|^기록:|^!!|접근이 안 돼서" | cut -c1-230
  echo "-- 원위치 + 그리퍼 열기"; $D/reset.sh 2>&1 | tail -4
  if echo "$OUT" | grep -q -E "접근이 안 돼서|^!!"; then echo "!! 이 회차가 시작되지 못해 시리즈를 멈춘다 (컵이 판 위에 있는지 확인)"; break; fi
  sleep 5
done
echo "################ 집계"; ~/trim_check_venv/bin/python $D/tally.py
