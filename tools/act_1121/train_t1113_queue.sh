#!/bin/bash
# 접시 기준/자르기 학습이 끝나면 11/13 학습 3개를 시작한다 (GPU 메모리 부족 방지)
cd ~/imitation_1121
while pgrep -f "job_name=act_plate_base" >/dev/null || pgrep -f "job_name=act_plate_crop" >/dev/null; do sleep 30; done
TR=$(cat runs/t1113_train_eps.txt)
for m in base crop mask; do
  HF_HUB_OFFLINE=1 nohup ~/lerobot-venv/bin/lerobot-train --policy.type=act --policy.push_to_hub=false --dataset.repo_id=local/t1113_$m --dataset.root=$PWD/datasets/v30_t1113_$m --dataset.episodes="$TR" --steps=12000 --log_freq=200 --save_freq=2000 --num_workers=4 --output_dir=runs/act_t1113_$m --job_name=act_t1113_$m > runs/act_t1113_$m.log 2>&1 &
  sleep 60
done
wait
