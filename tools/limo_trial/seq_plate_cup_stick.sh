#!/bin/bash
# 접시 → 컵 → 젓가락 집고 놓기 (12/02 사용자 지시). 어느 단계든 스캔·쥐기가 안 되면 다음 단계로 넘어가지 않고 멈춘다 (보고부터).
# 설정: 접시 100°, 컵 120°·0.315 m (보정 2번·올리기 0.2 mm·내리기 0.4 mm·스캔 1번), 젓가락 58.7°·0.321 m (12/02 사용자: 68.7° 에서 오른쪽으로 10°)
cd ~/limo_run
P_MODEL=~/Downloads/act_close_plate_full_chunk600_model_1125/models; C_MODEL=~/Downloads/act_cup_full_chunk600_model_1126/models; S_MODEL=~/Downloads/act_chopsticks_floor_chunk600_model_1128/models
for m in $P_MODEL $C_MODEL $S_MODEL; do [ -d "$m" ] || { echo "모델 폴더 없음: $m"; exit 2; }; done
st() { timeout 40 tailscale ssh wego@100.74.196.60 'docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py --json status 2>/dev/null | python3 -c "
import sys,json
L=[l for l in sys.stdin.read().splitlines() if l.startswith(\"{\")]
d=json.loads(L[-1]);print(d[\"busy\"], round(d[\"g\"],3), d[\"alarm\"][\"state\"])"' 2>&1 | grep -v setlocale | tail -1; }
wait_idle() { for i in $(seq 1 20); do R=$(st); case "$R" in False*) echo "대기 $i: $R"; return 0;; esac; sleep 2; done; echo "대기 시간 초과: $R"; return 1; }
grasp_done() { grep -q '"k": "end"' "$1/log.jsonl" 2>/dev/null; }
short() { grep -v -i "warn\|deprecat\|Loading weights\|setlocale" | grep -v "^  \(arc\|above\|place\|release\|up \|fold\)" | cut -c1-230; }
stop() { echo "################ 중단: $1 → 다음 단계로 넘어가지 않음 (보고부터) ################"; exit 1; }
newdir() { D=$(ls -dt ~/lerobot_runs/act_real/*_$1 2>/dev/null | head -1); [ -n "$D" ] && [ "$(stat -c %Y "$D")" -ge "$2" ] || { D=""; }; }

wait_idle || stop "시작 전 팔이 안 쉼"
echo "################ 1. 접시 ################"
T0=$(date +%s); ./cup_trial.sh seq_plate $P_MODEL 420 0 0 plate leftmost 2>&1 | short | tail -9
newdir plate $T0; [ -n "$D" ] && echo "접시 시험 폴더: $D" || stop "접시: 이번 시험 폴더가 없음"
grasp_done $D || stop "접시: 스캔·접근·쥐기가 끝까지 안 갔음 (놓기 생략)"
wait_idle || stop "접시: 쥔 뒤 팔이 안 쉼"
~/act_infer_venv/bin/python place_table_left.py --deg 100 --go 2>&1 | short | tail -4
wait_idle || stop "접시: 놓은 뒤 팔이 안 쉼"

echo "################ 2. 컵 ################"
T0=$(date +%s); ./cup_trial.sh seq_cup $C_MODEL 420 0 1 cup leftmost 2>&1 | short | tail -12
newdir cup $T0; [ -n "$D" ] && echo "컵 시험 폴더: $D" || stop "컵: 이번 시험 폴더가 없음"
grasp_done $D || stop "컵: 스캔·접근·보정·쥐기가 끝까지 안 갔음 (놓기 생략)"
wait_idle || stop "컵: 쥔 뒤 팔이 안 쉼"
G=$(st | awk '{print $2}'); echo "컵 쥔 뒤 그리퍼 $G"
python3 -c "import sys;sys.exit(0 if 0.30<float('$G')<0.50 else 1)" || stop "컵: 쥔 값이 아님 (그리퍼 $G, 쥐면 0.37~0.46)"
~/act_infer_venv/bin/python place_cup.py "$D" --plate -0.0134 0.2906 --deg 120 --radius 0.315 --go 2>&1 | short | tail -4
wait_idle || stop "컵: 놓은 뒤 팔이 안 쉼"

echo "################ 3. 젓가락 ################"
T0=$(date +%s); ./cup_trial.sh seq_stick $S_MODEL 420 0 1 chopsticks leftmost 2>&1 | short | tail -12
newdir chopsticks $T0; [ -n "$D" ] && echo "젓가락 시험 폴더: $D" || stop "젓가락: 이번 시험 폴더가 없음"
grasp_done $D || stop "젓가락: 스캔·접근·보정·쥐기가 끝까지 안 갔음 (놓기 생략)"
wait_idle || stop "젓가락: 쥔 뒤 팔이 안 쉼"
~/act_infer_venv/bin/python place_stick.py "$D" --plate -0.0134 0.2906 --cup -0.169 0.263 --deg 58.7 --radius 0.321 --go 2>&1 | short | tail -4
wait_idle
echo "################ 끝 ################"
