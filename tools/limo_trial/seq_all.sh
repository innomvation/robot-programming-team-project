#!/bin/bash
# 접시 → 컵 → 젓가락 쥐기·놓기를 이어서 한 번에 (12/01). ~/limo_run 에 두고 쓴다. 각 단계는 쥐기 직후 바로 놓는다 (쥔 채 오래 대기하면 그리퍼 모터가 가열돼 온도 경보). 설정: 접시 100°, 컵 120°·0.315 m, 젓가락 68.7°·0.321 m
cd ~/limo_run
wait_idle() {
  for i in $(seq 1 15); do
    S=$(timeout 40 tailscale ssh wego@100.74.196.60 'docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py --json status 2>/dev/null | python3 -c "
import sys,json
L=[l for l in sys.stdin.read().splitlines() if l.startswith(\"{\")]
d=json.loads(L[-1]);print(d[\"busy\"], round(d[\"g\"],3), d[\"alarm\"][\"state\"])"' 2>&1 | tail -1)
    case "$S" in False*) echo "대기 $i: $S"; return 0;; esac
    sleep 2
  done
  echo "대기 시간 초과: $S"; return 1
}
grasp_done() { grep -q '"k": "end"' "$1/log.jsonl" 2>/dev/null; }
short() { grep -v -i "warn\|deprecat\|Loading weights" | grep -v "^  \(arc\|above\|place\|release\|up \|fold\)" | cut -c1-230; }

echo "################ 1. 접시 ################"
./cup_trial.sh seq_plate ~/Downloads/act_close_plate_full_chunk600_model_1125/models 420 0 0 plate leftmost 2>&1 | short | tail -9
D=$(ls -dt ~/lerobot_runs/act_real/*_plate | head -1); echo "접시 시험 폴더: $D"
if grasp_done $D; then wait_idle && ~/act_infer_venv/bin/python place_table_left.py --deg 100 --go 2>&1 | short | tail -4; else echo "접시: 쥐기가 끝까지 안 갔음 → 놓기 생략"; fi

echo "################ 2. 컵 ################"
YAW=1.58 ./cup_trial_yaw.sh seq_cup ~/Downloads/act_cup_full_chunk600_model_1126/models 420 0 0 cup leftmost 2>&1 | short | tail -9
D=$(ls -dt ~/lerobot_runs/act_real/*_cup | head -1); echo "컵 시험 폴더: $D"
if grasp_done $D; then
  wait_idle
  G=$(timeout 40 tailscale ssh wego@100.74.196.60 'docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py --json status 2>/dev/null | python3 -c "
import sys,json
L=[l for l in sys.stdin.read().splitlines() if l.startswith(\"{\")]
print(round(json.loads(L[-1])[\"g\"],3))"' 2>&1 | tail -1)
  python3 -c "import sys;sys.exit(0 if 0.30<float('$G')<0.50 else 1)" && ~/act_infer_venv/bin/python place_cup.py "$D" --plate -0.0134 0.2906 --deg 120 --radius 0.315 --go 2>&1 | short | tail -4 || echo "컵을 쥔 값이 아님 (그리퍼 $G) → 놓기 생략"
else echo "컵: 쥐기가 끝까지 안 갔음 → 놓기 생략"; fi

echo "################ 3. 젓가락 ################"
./cup_trial.sh seq_stick2 ~/Downloads/act_chopsticks_floor_chunk600_model_1128/models 420 0 1 chopsticks leftmost 2>&1 | short | tail -9
D=$(ls -dt ~/lerobot_runs/act_real/*_chopsticks | head -1); echo "젓가락 시험 폴더: $D"
if grasp_done $D; then wait_idle && ~/act_infer_venv/bin/python place_stick.py "$D" --plate -0.0134 0.2906 --cup -0.169 0.263 --deg 68.7 --radius 0.321 --go 2>&1 | short | tail -4; else echo "젓가락: 쥐기가 끝까지 안 갔음 → 놓기 생략"; fi
echo "################ 끝 ################"
